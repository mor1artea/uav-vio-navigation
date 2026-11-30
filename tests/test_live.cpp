// Live operation (vio/live.h): threads, bounded queues, sources, the VS stream protocol.
//   - SensorBus: DROP counts what does not fit, BLOCK holds the producer until there is room, close
//     wakes a blocked producer, pop drains in arrival order across the streams;
//   - LiveRunner with session sources in two threads (unpaced, and paced 20x real time): exactly the
//     outputs of the in-order push (the replay);
//   - StreamDecoder: any chunking (1-byte pieces) gives the same messages; bad magic, unknown type,
//     wrong length are refused; the stream declaration ends the streams a sender does not have;
//   - StreamSource over TCP loopback: a sender thread streams the session, the outputs are identical;
//   - a slow consumer with DROP: the IMU queue overflows, drops are counted, the pipeline flags the
//     IMU gaps, nothing hangs;
//   - request_stop during a real-time run: everything ends within a second.

#include "synthetic.h"

#include "vio/live.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <thread>

namespace {

int failures = 0;

void check(bool ok, const char* what, double value = 0) {
    std::printf("%s %-70s %.4g\n", ok ? "ok  " : "FAIL", what, value);
    if (!ok) ++failures;
}

bool same(const std::vector<vio::OutputRecord>& a, const std::vector<vio::OutputRecord>& b) {
    if (a.size() != b.size() || a.empty()) return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (a[i].state.t != b[i].state.t || a[i].state.p != b[i].state.p || a[i].state.v != b[i].state.v || a[i].C != b[i].C ||
            a[i].qn.q.state != b[i].qn.q.state)
            return false;
    return true;
}

std::vector<vio::OutputRecord> reference(const vio::Session& s) {
    std::vector<vio::OutputRecord> out;
    vio::Pipeline p(synth::pipeline_config(), synth::sensors(s),
                    [&](vio::Timestamp t, vio::State& g) { return vio::interpolate_ground_truth(s.ground_truth, t, g); });
    p.set_output([&](const vio::OutputRecord& o) { out.push_back(o); });
    synth::push_in_order(p, s);
    return out;
}

void test_bus() {
    vio::BusConfig c;
    c.imu_capacity = 3;
    c.overflow = vio::Overflow::DROP;
    vio::SensorBus bus(c);
    int ok = 0;
    for (int i = 0; i < 5; ++i) {
        vio::SensorMessage m;
        m.kind = vio::SensorMessage::IMU;
        m.imu.t = i;
        ok += bus.push(m);
    }
    vio::SensorMessage f;
    f.kind = vio::SensorMessage::FRAME;
    const bool frame_ok = bus.push(f);
    check(ok == 3 && bus.stats().dropped[0] == 2 && frame_ok, "DROP: a full IMU queue drops and counts; other streams unaffected");
    vio::SensorMessage out;
    std::vector<int> order;
    while (bus.pop(out, std::chrono::milliseconds(1))) order.push_back(out.kind == vio::SensorMessage::IMU ? static_cast<int>(out.imu.t) : 99);
    check(order == std::vector<int>({0, 1, 2, 99}), "pop in arrival order across streams");

    c.overflow = vio::Overflow::BLOCK;
    vio::SensorBus b2(c);
    for (int i = 0; i < 3; ++i) {
        vio::SensorMessage m;
        m.kind = vio::SensorMessage::IMU;
        b2.push(m);
    }
    std::atomic<bool> pushed{false};
    std::thread t([&] {
        vio::SensorMessage m;
        m.kind = vio::SensorMessage::IMU;
        b2.push(m);
        pushed = true;
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const bool blocked = !pushed;
    b2.pop(out, std::chrono::milliseconds(10));
    t.join();
    check(blocked && pushed && b2.stats().dropped[0] == 0, "BLOCK: the producer waits for room, nothing dropped");
    std::atomic<bool> returned{false};
    std::thread t2([&] {
        vio::SensorMessage m;
        m.kind = vio::SensorMessage::IMU;
        b2.push(m);  // full again: blocks
        vio::SensorMessage m2;
        m2.kind = vio::SensorMessage::IMU;
        b2.push(m2);
        returned = true;
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    b2.close();
    t2.join();
    int drained = 0;
    while (b2.pop(out, std::chrono::milliseconds(1))) ++drained;
    check(returned && drained == 3, "close wakes a blocked producer; what was queued is still drained", drained);
}

std::vector<vio::OutputRecord> run_live(const vio::Session& s, double speed, vio::Overflow ov) {
    std::vector<vio::OutputRecord> out;
    vio::Pipeline p(synth::pipeline_config(), synth::sensors(s),
                    [&](vio::Timestamp t, vio::State& g) { return vio::interpolate_ground_truth(s.ground_truth, t, g); });
    p.set_output([&](const vio::OutputRecord& o) { out.push_back(o); });
    p.close_baro();
    p.close_landed();
    vio::BusConfig bc;
    bc.overflow = ov;
    vio::LiveRunner r(p, bc);
    vio::PaceClock clock{std::chrono::steady_clock::now(), s.imu.front().t, speed};
    r.add_source(std::make_unique<vio::SessionImuSource>(s, clock));
    r.add_source(std::make_unique<vio::SessionCameraSource>(s, clock, 5.0));
    r.start();
    r.join();
    return out;
}

void test_runner(const vio::Session& s, const std::vector<vio::OutputRecord>& ref) {
    check(same(ref, run_live(s, 0, vio::Overflow::BLOCK)), "two source threads, unpaced: outputs identical to the replay");
    const auto t0 = std::chrono::steady_clock::now();
    // BLOCK: the output must not depend on the speed of the machine (a sanitizer build is slower than
    // 20x real time); dropping under overflow is tested below.
    const auto paced = run_live(s, 20, vio::Overflow::BLOCK);
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    check(same(ref, paced) && wall > 0.4, "paced at 20x real time (frames 5 ms late): identical outputs", wall);
}

void test_decoder(const vio::Session& s) {
    std::vector<uint8_t> bytes;
    auto add = [&](const std::vector<uint8_t>& b) { bytes.insert(bytes.end(), b.begin(), b.end()); };
    add(vio::encode_streams(true, true, false, false));
    add(vio::encode_reference(s.ground_truth[0]));
    for (int i = 0; i < 30; ++i) add(vio::encode_imu(s.imu[i]));
    add(vio::encode_features(s.frames[1]));
    add(vio::encode_baro(123, 4.5));
    add(vio::encode_landed(124, 1));
    cv::Mat img(4, 5, CV_8UC1);
    for (int i = 0; i < 20; ++i) img.data[i] = static_cast<uint8_t>(i * 7);
    add(vio::encode_image(125, img));
    add(vio::encode_end());
    vio::StreamDecoder whole, bytewise;
    std::vector<vio::SensorMessage> a, b;
    const bool ok1 = whole.feed(bytes.data(), bytes.size(), a);
    bool ok2 = true;
    for (uint8_t c : bytes) ok2 &= bytewise.feed(&c, 1, b);
    check(ok1 && ok2 && a.size() == b.size() && a.size() == 2 + 1 + 30 + 4 && whole.ended() && bytewise.ended(),
          "decoder: whole buffer and 1-byte pieces give the same messages", static_cast<double>(a.size()));
    bool content = a[0].kind == vio::SensorMessage::END_BARO && a[1].kind == vio::SensorMessage::END_LANDED;
    content &= a[2].kind == vio::SensorMessage::REFERENCE && a[2].ref.q.isApprox(s.ground_truth[0].q) && a[2].ref.p == s.ground_truth[0].p;
    content &= a[3].kind == vio::SensorMessage::IMU && a[3].imu.t == s.imu[0].t && a[3].imu.accel == s.imu[0].accel;
    const auto& fr = a[33];
    content &= fr.kind == vio::SensorMessage::FRAME && fr.frame.frame.features.size() == s.frames[1].features.size() &&
               fr.frame.frame.features[3].uv == s.frames[1].features[3].uv;
    content &= a[34].kind == vio::SensorMessage::BARO && a[34].value == 4.5 && a[35].ivalue == 1;
    content &= a[36].frame.image.cols == 5 && a[36].frame.image.rows == 4 && a[36].frame.image.data[19] == 133;
    check(content, "decoder: undeclared streams ended, reference, IMU, features, baro, landed, image exact");
    std::vector<vio::SensorMessage> c;
    vio::StreamDecoder bad;
    std::vector<uint8_t> junk = {'X', 'S', 1, 0, 0, 0, 0, 0};
    check(!bad.feed(junk.data(), junk.size(), c), "decoder: bad magic refused");
    vio::StreamDecoder bad2;
    std::vector<uint8_t> unk = {'V', 'S', 99, 0, 0, 0, 0, 0};
    check(!bad2.feed(unk.data(), unk.size(), c), "decoder: unknown record type refused");
    vio::StreamDecoder bad3;
    std::vector<uint8_t> shortimu = {'V', 'S', 1, 0, 8, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8};
    check(!bad3.feed(shortimu.data(), shortimu.size(), c), "decoder: wrong record length refused");
    vio::StreamDecoder part;
    std::vector<uint8_t> half(bytes.begin(), bytes.begin() + 20);
    c.clear();
    check(part.feed(half.data(), half.size(), c) && c.size() == 2, "decoder: an incomplete record waits for the rest");
}

void test_stream_source(const vio::Session& s, const std::vector<vio::OutputRecord>& ref) {
    std::vector<vio::OutputRecord> out;
    vio::ReferenceStore refs;
    vio::Pipeline p(synth::pipeline_config(), synth::sensors(s), [&](vio::Timestamp t, vio::State& g) { return refs.lookup(t, g); });
    p.set_output([&](const vio::OutputRecord& o) { out.push_back(o); });
    vio::BusConfig bc;
    bc.overflow = vio::Overflow::BLOCK;
    vio::LiveRunner r(p, bc);
    r.set_reference_store(&refs);
    auto src = std::make_unique<vio::StreamSource>(0);
    std::string err;
    const bool listening = src->listen(err);
    const int port = src->port();
    r.add_source(std::move(src));
    r.start();
    std::thread sender([&] {
        const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_port = htons(static_cast<uint16_t>(port));
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (::connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) return;
        auto send = [&](const std::vector<uint8_t>& b) {
            size_t at = 0;
            while (at < b.size()) {
                const ssize_t n = ::send(fd, b.data() + at, b.size() - at, MSG_NOSIGNAL);
                if (n <= 0) return;
                at += static_cast<size_t>(n);
            }
        };
        send(vio::encode_streams(true, true, false, false));
        for (const auto& g : s.ground_truth) send(vio::encode_reference(g));
        size_t i = 0, k = 0;
        while (i < s.imu.size() || k < s.frames.size()) {
            if (k == s.frames.size() || (i < s.imu.size() && s.imu[i].t <= s.frames[k].t)) send(vio::encode_imu(s.imu[i++]));
            else send(vio::encode_features(s.frames[k++]));
        }
        send(vio::encode_end());
        ::close(fd);
    });
    sender.join();
    r.join();
    check(listening && same(ref, out), "TCP stream (loopback) through the runner: identical outputs", static_cast<double>(out.size()));
}

void test_overflow_and_stop(const vio::Session& s) {
    // A consumer that is slower than real time at 50x: the IMU queue (20) overflows.
    vio::PipelineConfig cfg = synth::pipeline_config();
    size_t n_out = 0;
    bool gap_flagged = false;
    vio::Pipeline p(cfg, synth::sensors(s),
                    [&](vio::Timestamp t, vio::State& g) { return vio::interpolate_ground_truth(s.ground_truth, t, g); });
    p.set_max_wait(0.15);
    p.close_baro();
    p.close_landed();
    p.set_output([&](const vio::OutputRecord& o) {
        ++n_out;
        gap_flagged |= (o.qn.q.fails & vio::FAIL_IMU_GAP) != 0;
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    });
    vio::BusConfig bc;
    bc.imu_capacity = 20;
    bc.frame_capacity = 5;
    bc.overflow = vio::Overflow::DROP;
    {
        vio::LiveRunner r(p, bc);
        vio::PaceClock clock{std::chrono::steady_clock::now(), s.imu.front().t, 50};
        r.add_source(std::make_unique<vio::SessionImuSource>(s, clock));
        r.add_source(std::make_unique<vio::SessionCameraSource>(s, clock));
        r.start();
        r.join();
        const auto st = r.stats();
        check(st.bus.dropped[0] > 0 && n_out > 0 && gap_flagged, "slow consumer: IMU drops counted, IMU gaps flagged, run completes",
              static_cast<double>(st.bus.dropped[0]));
    }
    // Stop in the middle of a real-time run.
    vio::Pipeline p2(cfg, synth::sensors(s),
                     [&](vio::Timestamp t, vio::State& g) { return vio::interpolate_ground_truth(s.ground_truth, t, g); });
    vio::LiveRunner r2(p2, vio::BusConfig{});
    vio::PaceClock clock{std::chrono::steady_clock::now(), s.imu.front().t, 1};
    r2.add_source(std::make_unique<vio::SessionImuSource>(s, clock));
    r2.add_source(std::make_unique<vio::SessionCameraSource>(s, clock));
    r2.start();
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    const auto t0 = std::chrono::steady_clock::now();
    r2.request_stop();
    r2.join();
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    check(ms < 1000 && p2.pending_frames() == 0, "stop during a real-time run: all threads end within 1 s, nothing left pending", ms);
}

}  // namespace

int main() {
    test_bus();
    const vio::Session s = synth::make_session(synth::weave(), 12);
    const auto ref = reference(s);
    test_runner(s, ref);
    test_decoder(s);
    test_stream_source(s, ref);
    test_overflow_and_stop(s);
    return failures == 0 ? 0 : 1;
}
