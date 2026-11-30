// UDP transport for MAVLink (IPv4, POSIX sockets), and the ODOMETRY publisher on top of it.
//
// UdpSender never blocks and never throws on a send: a missing receiver (ICMP port unreachable,
// reported by Linux on a later send as ECONNREFUSED), a full socket buffer or an unreachable network
// is counted and the message is dropped. UDP gives no delivery guarantee; the receiver sees lost
// messages as gaps in the MAVLink sequence number (OdometryReceiver counts them).
//
// Safety: the publisher only sends to a loopback address (127.0.0.0/8) unless allow_remote is set
// explicitly. A successful send is an interface test, not proof that a flight controller fused it.
#pragma once

#include "vio/mavlink_odometry.h"

#include <chrono>
#include <cstdint>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

namespace vio {

class UdpSender {
public:
    UdpSender() = default;
    ~UdpSender();
    UdpSender(const UdpSender&) = delete;
    UdpSender& operator=(const UdpSender&) = delete;

    // host: dotted IPv4 or "localhost". Returns false with a message in error().
    bool open(const std::string& host, int port);
    bool send(const std::vector<uint8_t>& bytes);
    void close();
    bool is_open() const { return fd_ >= 0; }
    bool loopback() const { return loopback_; }
    const std::string& error() const { return error_; }
    size_t sent() const { return sent_; }
    size_t failed() const { return failed_; }
    size_t refused() const { return refused_; }  // ECONNREFUSED: nobody listening

private:
    int fd_ = -1;
    bool loopback_ = false;
    std::string error_;
    size_t sent_ = 0, failed_ = 0, refused_ = 0;
};

class UdpReceiver {
public:
    UdpReceiver() = default;
    ~UdpReceiver();
    UdpReceiver(const UdpReceiver&) = delete;
    UdpReceiver& operator=(const UdpReceiver&) = delete;
    // port 0: any free port (port() tells which). Binds 127.0.0.1 unless host is given.
    bool open(int port, const std::string& host = "127.0.0.1");
    int port() const { return port_; }
    // One datagram, waiting at most timeout_ms. Empty on timeout or error.
    std::vector<uint8_t> receive(int timeout_ms);
    void close();
    const std::string& error() const { return error_; }

private:
    int fd_ = -1;
    int port_ = 0;
    std::string error_;
};

// Parses a MAVLink 2 frame (checks the checksum against crc_extra for msgid). Returns false for
// anything else (MAVLink 1, wrong checksum, too short).
struct Mavlink2Frame {
    uint8_t seq = 0, sysid = 0, compid = 0;
    uint32_t msgid = 0;
    std::vector<uint8_t> payload;  // zero-extended to full length by decode_odometry
};
bool parse_mavlink2(const std::vector<uint8_t>& bytes, uint8_t crc_extra, Mavlink2Frame& out);

// Fields of an ODOMETRY payload (inverse of pack_odometry_payload; floats as sent).
struct DecodedOdometry {
    uint64_t time_usec = 0;
    float x = 0, y = 0, z = 0, q[4] = {0, 0, 0, 0}, vx = 0, vy = 0, vz = 0, rates[3] = {0, 0, 0};
    float pose_covariance[21] = {}, velocity_covariance[21] = {};
    uint8_t frame_id = 0, child_frame_id = 0, reset_counter = 0, estimator_type = 0;
    int8_t quality = 0;
};
bool decode_odometry(const Mavlink2Frame& f, DecodedOdometry& out);

struct PublisherConfig {
    std::string udp_host;  // empty: no UDP
    int udp_port = 14550;
    bool allow_remote = false;
    std::string file;      // empty: no file
    uint8_t sysid = 1, compid = kMavCompVio;
};

struct PublisherStats {
    size_t built = 0;             // messages made
    size_t dropped_not_newer = 0;  // time_usec not after the previous one: never sent
    size_t udp_sent = 0, udp_failed = 0, udp_refused = 0, file_written = 0;
    size_t invalid = 0;            // sent with quality -1 (LOST / no valid position)
    double max_gap_s = 0;          // largest time_usec gap between consecutive messages
    double max_wall_gap_s = 0;     // largest wall-clock gap between consecutive sends
    double first_t = -1, last_t = -1;  // time_usec of the first / last message, s
};

// Sends one ODOMETRY per estimate, in time order, to the configured sinks.
class OdometryPublisher {
public:
    bool open(const PublisherConfig& cfg, std::string& error);
    // false: not sent (not newer than the previous message).
    bool publish(const OdometryMessage& m);
    void close();
    const PublisherStats& stats() const { return st_; }
    bool active() const { return udp_.is_open() || file_.is_open(); }

private:
    PublisherConfig cfg_;
    UdpSender udp_;
    std::ofstream file_;
    uint8_t seq_ = 0;
    bool have_last_ = false;
    uint64_t last_t_ = 0;
    std::chrono::steady_clock::time_point last_wall_;
    PublisherStats st_;
};

}  // namespace vio
