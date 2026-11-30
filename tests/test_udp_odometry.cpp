// ODOMETRY over UDP (vio/udp.h, vio/output.h): what a receiver gets is what the estimate says.
//   - loopback: every message arrives, parses with a good checksum, and decodes to the values sent
//     (time, position NED, quaternion w x y z body FRD -> NED, body velocity, frames, covariance
//     upper triangle in row-major order, quality);
//   - make_odometry: body velocity is R^T v (checked against a rotated vector), LOST and non-finite
//     estimates go out as NaN position, NaN covariance[0] and quality -1, never as a valid position;
//   - the publisher never sends an estimate that is not newer than the previous one;
//   - no receiver: sends fail without blocking or throwing and are counted (ECONNREFUSED);
//   - packet loss is visible to a receiver as gaps in the sequence number;
//   - a non-loopback destination is refused unless allowed explicitly;
//   - close and destruction are safe in any order, publishing after close does nothing.

#include "vio/output.h"
#include "vio/udp.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace {

int failures = 0;

void check(bool ok, const char* what, double value = 0) {
    std::printf("%s %-66s %.3g\n", ok ? "ok  " : "FAIL", what, value);
    if (!ok) ++failures;
}

vio::OutputRecord record(vio::Timestamp t_ns) {
    vio::OutputRecord r;
    r.state.t = t_ns;
    r.state.p = Eigen::Vector3d(12.5, -3.25, -41.0);
    r.state.q = Eigen::Quaterniond(Eigen::AngleAxisd(0.6, Eigen::Vector3d(0.2, 0.3, 0.9).normalized()));
    r.state.v = Eigen::Vector3d(8.0, -1.5, 0.3);
    r.state.bg = Eigen::Vector3d(0.001, -0.002, 0.0005);
    Eigen::Matrix<double, 9, 9> A = Eigen::Matrix<double, 9, 9>::Random() * 0.1;
    r.C = A * A.transpose() + 0.01 * Eigen::Matrix<double, 9, 9>::Identity();
    r.C_bg = 1e-6 * Eigen::Matrix3d::Identity();
    r.gyro = Eigen::Vector3d(0.05, -0.02, 0.1);
    r.decision.position_valid = r.decision.velocity_valid = true;
    r.decision.quality = 77;
    return r;
}

void test_loopback() {
    vio::UdpReceiver rx;
    check(rx.open(0), "receiver bound to a free loopback port", rx.port());
    vio::OdometryPublisher pub;
    vio::PublisherConfig pc;
    pc.udp_host = "127.0.0.1";
    pc.udp_port = rx.port();
    pc.sysid = 7;
    std::string err;
    check(pub.open(pc, err), "publisher opened to loopback");
    const int n = 50;
    std::vector<vio::OdometryMessage> sent;
    for (int i = 0; i < n; ++i) {
        const vio::OutputRecord r = record(1'000'000'000LL + i * 200'000'000LL);
        sent.push_back(vio::make_odometry(r, 0.004, 0.03));
        pub.publish(sent.back());
    }
    int got = 0, good = 0;
    uint8_t expect_seq = 0;
    bool seq_ok = true;
    for (int i = 0; i < n; ++i) {
        const auto bytes = rx.receive(500);
        if (bytes.empty()) break;
        ++got;
        vio::Mavlink2Frame f;
        vio::DecodedOdometry d;
        if (!vio::parse_mavlink2(bytes, vio::kMavOdometryCrcExtra, f) || !vio::decode_odometry(f, d)) continue;
        seq_ok &= f.seq == expect_seq++ && f.sysid == 7 && f.compid == 197;
        const vio::OdometryMessage& m = sent[i];
        bool ok = d.time_usec == m.time_usec && d.frame_id == 20 && d.child_frame_id == 12 &&
                  d.estimator_type == 3 && d.quality == 77;
        ok &= std::abs(d.x - m.p.x()) < 1e-5 && std::abs(d.y - m.p.y()) < 1e-5 && std::abs(d.z - m.p.z()) < 1e-5;
        ok &= std::abs(d.q[0] - m.q.w()) < 1e-6 && std::abs(d.q[1] - m.q.x()) < 1e-6 &&
              std::abs(d.q[2] - m.q.y()) < 1e-6 && std::abs(d.q[3] - m.q.z()) < 1e-6;
        int idx = 0;
        for (int a = 0; a < 6; ++a)
            for (int b = a; b < 6; ++b, ++idx)
                ok &= std::abs(d.pose_covariance[idx] - static_cast<float>(m.pose_cov(a, b))) <= 1e-6 * (1 + std::abs(m.pose_cov(a, b)));
        good += ok;
    }
    check(got == n && good == n, "loopback: all messages arrive and decode to the values sent", good);
    check(seq_ok, "loopback: sequence 0, 1, 2 ..., sysid 7, compid 197");
    check(pub.stats().udp_sent == static_cast<size_t>(n) && pub.stats().udp_failed == 0, "publisher counts", pub.stats().udp_sent);
}

void test_message_content() {
    vio::OutputRecord r = record(5'000'000'000LL);
    const vio::OdometryMessage m = vio::make_odometry(r, 0.004, 0.03);
    // Body velocity: rotating it back with q gives the world velocity.
    const double dv = (r.state.q * m.v_body - r.state.v).norm();
    check(dv < 1e-12 && m.position_valid && m.velocity_valid && m.quality == 77, "body velocity is R^T v (FRD), valid", dv);
    check(m.time_usec == 5'000'000 && (m.rates - (r.gyro - r.state.bg)).norm() < 1e-15, "time in us from the estimate, rates = gyro - bias");
    // Upper triangle, row major: row 0 is indices 0-5, (1,1) is 6, (1,2) is 7.
    const auto payload = vio::pack_odometry_payload(m);
    float c7;
    std::memcpy(&c7, payload.data() + 8 + 4 * 13 + 4 * 7, 4);
    check(std::abs(c7 - static_cast<float>(r.C(1, 2))) < 1e-6, "pose_covariance[7] is element (1,2): row-major upper triangle", c7);

    r.decision.position_valid = false;  // LOST
    r.decision.quality = -1;
    vio::OdometryMessage lost = vio::make_odometry(r, 0.004, 0.03);
    vio::Mavlink2Frame f;
    vio::DecodedOdometry d;
    const auto bytes = vio::mavlink2_frame(vio::kMavOdometryId, vio::kMavOdometryCrcExtra, vio::pack_odometry_payload(lost), 0, 1, 197);
    vio::parse_mavlink2(bytes, vio::kMavOdometryCrcExtra, f);
    vio::decode_odometry(f, d);
    check(std::isnan(d.x) && std::isnan(d.vx) && std::isnan(d.pose_covariance[0]) && d.quality == -1,
          "LOST: NaN position, velocity, covariance[0]; quality -1");
    // A NaN in the state with a "valid" decision must not go out as valid.
    r = record(6'000'000'000LL);
    r.state.p.x() = std::numeric_limits<double>::quiet_NaN();
    const vio::OdometryMessage bad = vio::make_odometry(r, 0.004, 0.03);
    check(!bad.position_valid && !bad.velocity_valid && bad.quality == -1, "non-finite estimate: sent as invalid, quality -1");
    r = record(7'000'000'000LL);
    r.C(6, 6) = std::numeric_limits<double>::infinity();
    const vio::OdometryMessage badv = vio::make_odometry(r, 0.004, 0.03);
    check(badv.position_valid && !badv.velocity_valid, "non-finite velocity covariance: velocity invalid, position kept");
    // A corrupted byte fails the checksum.
    auto broken = bytes;
    broken[20] ^= 0x40;
    check(!vio::parse_mavlink2(broken, vio::kMavOdometryCrcExtra, f), "corrupted frame refused by the checksum");
}

void test_order_and_errors() {
    vio::OdometryPublisher pub;
    vio::PublisherConfig pc;
    pc.udp_host = "127.0.0.1";
    pc.udp_port = 9;  // discard port, nothing listens in the test container
    vio::UdpReceiver probe;  // find a port that is surely closed: bind, take its number, close
    probe.open(0);
    pc.udp_port = probe.port();
    probe.close();
    std::string err;
    check(pub.open(pc, err), "publisher opens without a receiver (UDP has no connection)");
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 20; ++i) pub.publish(vio::make_odometry(record(1'000'000'000LL + i * 100'000'000LL), 0.004, 0.03));
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    const auto& st = pub.stats();
    check(st.built == 20 && st.udp_failed > 0 && st.udp_refused > 0 && ms < 200,
          "no receiver: sends fail fast and are counted as refused", static_cast<double>(st.udp_refused));
    // Not newer: dropped, never re-stamped.
    const size_t before = st.built;
    const bool same = pub.publish(vio::make_odometry(record(1'000'000'000LL + 19 * 100'000'000LL), 0.004, 0.03));
    const bool older = pub.publish(vio::make_odometry(record(500'000'000LL), 0.004, 0.03));
    check(!same && !older && pub.stats().built == before && pub.stats().dropped_not_newer == 2,
          "estimates not newer than the last one are not sent", static_cast<double>(pub.stats().dropped_not_newer));
    pub.close();
    pub.close();
    check(!pub.publish(vio::make_odometry(record(9'000'000'000LL), 0.004, 0.03)) && !pub.active(),
          "publish after close sends nothing");

    vio::OdometryPublisher remote;
    pc.udp_host = "192.0.2.10";  // TEST-NET-1, never routed
    check(!remote.open(pc, err), "non-loopback destination refused without allow_remote");
    std::printf("     (%s)\n", err.c_str());
    pc.udp_host = "not-an-address";
    check(!remote.open(pc, err), "bad address refused");
    pc.udp_host = "127.0.0.1";
    pc.udp_port = 70000;
    check(!remote.open(pc, err), "port out of range refused");
}

void test_loss_detection() {
    // A receiver sees lost datagrams as sequence gaps: drop every 5th message on the way.
    uint8_t last = 0;
    bool have = false;
    int gaps = 0, lost = 0;
    for (int i = 0; i < 300; ++i) {
        if (i % 5 == 4) continue;  // lost on the network
        const auto bytes = vio::mavlink2_frame(vio::kMavOdometryId, vio::kMavOdometryCrcExtra,
                                               vio::pack_odometry_payload(vio::make_odometry(record(1'000'000'000LL + i), 0.004, 0.03)),
                                               static_cast<uint8_t>(i), 1, 197);
        vio::Mavlink2Frame f;
        if (!vio::parse_mavlink2(bytes, vio::kMavOdometryCrcExtra, f)) continue;
        if (have) {
            const uint8_t step = static_cast<uint8_t>(f.seq - last);
            if (step != 1) ++gaps, lost += step - 1;
        }
        have = true;
        last = f.seq;
    }
    // 60 dropped; the last one (i = 299) has no successor, so a receiver can see 59 of them.
    check(lost == 59 && gaps == 59, "lost datagrams counted from the sequence number (wraps at 256)", lost);
}

}  // namespace

int main() {
    test_loopback();
    test_message_content();
    test_order_and_errors();
    test_loss_detection();
    return failures == 0 ? 0 : 1;
}
