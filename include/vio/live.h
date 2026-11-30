// Live operation of the pipeline (vio/pipeline.h): sensor sources run in their own threads and put
// their measurements on a SensorBus (bounded, per stream); one consumer thread takes them in arrival
// order and feeds the Pipeline, which alone decides the processing order (by time stamps), so the
// estimate does not depend on thread timing. Outputs are made in the consumer thread.
//
//   source threads (IMU / camera / stream)  ->  SensorBus  ->  consumer: Pipeline  ->  output callback
//
// Sources (adapters), all behind SensorSource:
//   - SessionImuSource, SessionCameraSource: a recorded session, as fast as possible or paced to
//     real time x speed (the two share one clock, so the streams interleave as they would live);
//   - StreamSource: a TCP connection carrying the "VS" stream protocol below, used by
//     sim/live_bridge.py (SITL MAVLink + Gazebo camera) and tools/stream_session.py;
//   - tests add synthetic sources.
// A source for the Pi camera / FC serial link is not written yet: it only has to implement
// SensorSource::run and push the same messages (docs/LINUX_VALIDATION_HANDOFF.md).
//
// Overflow: each stream has a capacity. DROP (live): a measurement that finds its stream full is
// dropped and counted; the pipeline then sees a gap (an IMU gap is detected and flagged by the
// quality monitor, a missing frame is just a missing frame). BLOCK (recorded data): the source waits.
//
// "VS" stream protocol (little endian), one record after the other on a TCP connection:
//   uint8 'V', uint8 'S', uint8 type, uint8 0, uint32 payload length, payload
//   type 1 IMU      int64 t_ns, double gyro x y z (rad/s, body FRD), double accel x y z (m/s^2,
//                   specific force, body FRD)
//   type 2 image    int64 t_ns, int32 width, int32 height, width*height uint8 (grey)
//   type 3 baro     int64 t_ns, double altitude m (up)
//   type 4 landed   int64 t_ns, int32 MAV_LANDED_STATE
//   type 5 end      (no payload): the sender is done, every stream of this connection ends
//   type 6 features int64 t_ns, int32 n, n x (int64 id, double u, double v)
//   type 7 reference int64 t_ns, double p x y z, double q w x y z, double v x y z: start reference
//                   (attitude from the compass / FC; position and velocity, if known), optionally
//                   followed by double bg x y z, ba x y z (payload 88 or 136 bytes)
//   type 8 streams  uint8 bits (1 IMU, 2 camera, 4 baro, 8 landed): the streams this sender carries,
//                   sent first; the others end at once, so nothing waits for a stream that never comes
// All times in one clock (the IMU clock); camera frames with their exposure time in that clock.
#pragma once

#include "vio/pipeline.h"
#include "vio/session.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace vio {

struct SensorMessage {
    enum Kind { IMU, FRAME, BARO, LANDED, REFERENCE, END_IMU, END_CAMERA, END_BARO, END_LANDED };
    Kind kind = IMU;
    ImuSample imu;
    InputFrame frame;
    Timestamp t = 0;
    double value = 0;
    int ivalue = 0;
    State ref;
    std::chrono::steady_clock::time_point arrival;  // set by the bus
    uint64_t order = 0;                             // arrival order, set by the bus
};

enum class Overflow { BLOCK, DROP };

struct BusConfig {
    size_t imu_capacity = 2000;   // 10 s at 200 Hz
    size_t frame_capacity = 30;   // 1 s at 30 Hz
    size_t aux_capacity = 500;    // baro, landed, reference
    Overflow overflow = Overflow::DROP;
};

struct BusStats {
    size_t pushed[3] = {0, 0, 0};    // imu, frames, aux
    size_t dropped[3] = {0, 0, 0};
    size_t high_water[3] = {0, 0, 0};
};

class SensorBus {
public:
    explicit SensorBus(const BusConfig& cfg) : cfg_(cfg) {}
    // false: dropped (full with Overflow::DROP) or the bus is closed.
    bool push(SensorMessage m);
    // The oldest message by arrival; false after timeout, or when closed and empty.
    bool pop(SensorMessage& out, std::chrono::milliseconds timeout);
    void close();  // wakes everyone; pushes fail from now on, pop drains what is left
    bool closed() const;
    BusStats stats() const;

private:
    static int lane(SensorMessage::Kind k);
    BusConfig cfg_;
    mutable std::mutex mu_;
    std::condition_variable cv_push_, cv_pop_;
    std::deque<SensorMessage> q_[3];
    uint64_t next_order_ = 0;
    bool closed_ = false;
    BusStats st_;
};

class SensorSource {
public:
    virtual ~SensorSource() = default;
    virtual std::string name() const = 0;
    // Pushes measurements until the data ends or stop is set; ends its streams with END_* messages.
    virtual void run(SensorBus& bus, const std::atomic<bool>& stop) = 0;
};

// Common clock for paced session sources: wall time = start + (t - t0) / speed. speed <= 0: no pacing.
struct PaceClock {
    std::chrono::steady_clock::time_point start;
    Timestamp t0 = 0;
    double speed = 0;
    // Sleeps until t is due, waking up early if stop is set. False if stopped.
    bool wait(Timestamp t, const std::atomic<bool>& stop) const;
};

// IMU, baro and landed flag of a session (the FC link), in time order.
class SessionImuSource : public SensorSource {
public:
    SessionImuSource(const Session& s, PaceClock clock) : s_(s), clock_(clock) {}
    std::string name() const override { return "session imu"; }
    void run(SensorBus& bus, const std::atomic<bool>& stop) override;

private:
    const Session& s_;
    PaceClock clock_;
};

// Camera frames of a session (feature tracks, or images read from disk in this thread), each
// delivered latency_ms after its time stamp; drop_every > 0 drops every n-th frame (tests).
class SessionCameraSource : public SensorSource {
public:
    SessionCameraSource(const Session& s, PaceClock clock, double latency_ms = 0, bool load_images = true)
        : s_(s), clock_(clock), latency_ms_(latency_ms), load_images_(load_images) {}
    std::string name() const override { return "session camera"; }
    void run(SensorBus& bus, const std::atomic<bool>& stop) override;

private:
    const Session& s_;
    PaceClock clock_;
    double latency_ms_;
    bool load_images_;
};

// Decoder of the VS protocol: feed() bytes in any chunking, take the decoded messages.
class StreamDecoder {
public:
    // Returns false on a protocol error (bad magic, unknown type, wrong length); error() says why.
    bool feed(const uint8_t* data, size_t n, std::vector<SensorMessage>& out);
    const std::string& error() const { return error_; }
    bool ended() const { return ended_; }

private:
    std::vector<uint8_t> buf_;
    std::string error_;
    bool ended_ = false;
};
// Encoder (tests and C++ senders); tools/stream_session.py is the Python one.
std::vector<uint8_t> encode_imu(const ImuSample& m);
std::vector<uint8_t> encode_features(const CameraFrame& f);
std::vector<uint8_t> encode_image(Timestamp t, const cv::Mat& grey);
std::vector<uint8_t> encode_baro(Timestamp t, double alt);
std::vector<uint8_t> encode_landed(Timestamp t, int state);
std::vector<uint8_t> encode_reference(const State& s);
std::vector<uint8_t> encode_end();
std::vector<uint8_t> encode_streams(bool imu, bool camera, bool baro, bool landed);

// Listens on 127.0.0.1:port (loopback only), accepts one sender, decodes until it sends "end" or
// disconnects, then ends all streams.
class StreamSource : public SensorSource {
public:
    explicit StreamSource(int port) : port_(port) {}
    ~StreamSource() override;
    std::string name() const override { return "stream"; }
    // Binds the socket now (so a sender can connect as soon as this returns); port 0 picks one.
    bool listen(std::string& error);
    int port() const { return port_; }
    void run(SensorBus& bus, const std::atomic<bool>& stop) override;
    const std::string& error() const { return error_; }
    size_t bytes() const { return bytes_; }

private:
    int port_;
    int listen_fd_ = -1;
    std::string error_;
    size_t bytes_ = 0;
};

// Start references from a stream (type 7) or any other source: the attitude (and position,
// velocity) the filter starts from. lookup(t) interpolates between the two references around t,
// or, live, takes the newest one at or before t if it is at most max_age_s old.
class ReferenceStore {
public:
    void add(const State& s);
    bool lookup(Timestamp t, State& out, double max_age_s = 0.2) const;
    size_t size() const { return refs_.size(); }

private:
    std::vector<State> refs_;
};

struct LiveStats {
    BusStats bus;
    size_t messages = 0;  // taken from the bus by the consumer
};

// Runs the sources and the consumer. The pipeline (and the output callback) is used by the
// consumer thread only.
class LiveRunner {
public:
    LiveRunner(Pipeline& pipeline, const BusConfig& cfg);
    ~LiveRunner();
    void add_source(std::unique_ptr<SensorSource> s);
    void set_reference_store(ReferenceStore* refs) { refs_ = refs; }
    void start();
    // Asks every thread to stop: sources stop producing, the consumer feeds what is queued and
    // ends the streams (pending frames are processed with the IMU that is there). Idempotent.
    void request_stop();
    // Waits for the sources to finish (end of data) and the consumer to drain the bus.
    void join();
    LiveStats stats() const;

private:
    void consume();
    Pipeline& pipeline_;
    SensorBus bus_;
    ReferenceStore* refs_ = nullptr;
    std::vector<std::unique_ptr<SensorSource>> sources_;
    std::vector<std::thread> threads_;
    std::thread consumer_;
    std::atomic<bool> stop_{false};
    std::atomic<int> running_sources_{0};
    std::atomic<size_t> messages_{0};
    bool started_ = false, joined_ = false;
};

}  // namespace vio
