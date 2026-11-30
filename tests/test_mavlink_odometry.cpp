// MAVLink ODOMETRY packing (vio/mavlink_odometry.h): the checksum, and one whole frame compared byte
// for byte with the frame pymavlink 2.4 (common dialect) builds for the same values. The reference
// came from:
//   mav = mavlink.MAVLink(None, srcSystem=1, srcComponent=197)
//   mavlink.MAVLink_odometry_message(123456789012, 20, 12, 1.5, -2.25, -40.0, [0.9, 0.1, -0.2, 0.3],
//       5.0, 0.5, -0.25, 0.01, -0.02, 0.03, [0.001 * (i + 1) for i in range(21)], [nan] + [0.0] * 20,
//       7, 3, 85).pack(mav)
// Also checks the body velocity covariance against a numerical Jacobian.

#include "vio/mavlink_odometry.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>

namespace {

int failures = 0;

void check(bool ok, const char* what, double value = 0) {
    std::printf("%s %-62s %.3g\n", ok ? "ok  " : "FAIL", what, value);
    if (!ok) ++failures;
}

const char* kReference =
    "fde900000001c54b0100141a99be1c0000000000c03f000010c0000020c26666663fcdcccc3dcdcc4cbe9a99993e0000"
    "a0400000003f000080be0ad7233c0ad7a3bc8fc2f53c6f12833a6f12033ba69b443b6f12833b0ad7a33ba69bc43b4260"
    "e53b6f12033cbc74133c0ad7233c5839343ca69b443cf4fd543c4260653c8fc2753c6f12833c96438b3cbc74933ce3a5"
    "9b3c0ad7a33c3108ac3c0000c07f00000000000000000000000000000000000000000000000000000000000000000000"
    "00000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000140c"
    "070355dffc";

void test_crc() {
    const char* s = "123456789";
    const uint16_t crc = vio::mavlink_crc(reinterpret_cast<const uint8_t*>(s), 9);
    check(crc == 0x6F91, "CRC-16/MCRF4XX check value 0x6F91", crc);
}

void test_frame() {
    vio::OdometryMessage m;
    m.time_usec = 123456789012ULL;
    m.p = Eigen::Vector3d(1.5, -2.25, -40.0);
    m.q = Eigen::Quaterniond(0.9, 0.1, -0.2, 0.3);  // not normalized: the bytes only
    m.v_body = Eigen::Vector3d(5.0, 0.5, -0.25);
    m.rates = Eigen::Vector3d(0.01, -0.02, 0.03);
    int k = 0;
    for (int i = 0; i < 6; ++i)
        for (int j = i; j < 6; ++j) m.pose_cov(i, j) = 0.001 * (++k);
    m.vel_cov(0, 0) = std::numeric_limits<double>::quiet_NaN();
    m.position_valid = m.velocity_valid = true;
    m.reset_counter = 7;
    m.quality = 85;
    const auto payload = vio::pack_odometry_payload(m);
    check(payload.size() == 233, "payload 233 bytes before truncation", static_cast<double>(payload.size()));
    const auto f = vio::mavlink2_frame(vio::kMavOdometryId, vio::kMavOdometryCrcExtra, payload, 0, 1, vio::kMavCompVio);
    std::string hex;
    char b[3];
    for (uint8_t c : f) {
        std::snprintf(b, sizeof(b), "%02x", c);
        hex += b;
    }
    check(hex == kReference, "frame identical to pymavlink's", static_cast<double>(f.size()));
    if (hex != kReference) std::printf("     got %s\n", hex.c_str());

    // Invalid position: NaN position and first covariance element, quality kept as given.
    m.position_valid = false;
    const auto p2 = vio::pack_odometry_payload(m);
    float x, c0;
    std::memcpy(&x, p2.data() + 8, 4);
    std::memcpy(&c0, p2.data() + 8 + 4 * 13, 4);
    check(std::isnan(x) && std::isnan(c0), "invalid position: x and pose_covariance[0] NaN");
}

void test_body_velocity_covariance() {
    const Eigen::Quaterniond q = Eigen::Quaterniond(Eigen::AngleAxisd(0.7, Eigen::Vector3d(0.3, -0.5, 0.8).normalized()));
    const Eigen::Vector3d v(6, -2, 1);
    // Numerical Jacobian of v_body = (Exp(dtheta) R)^T (v + dv) over [theta, v].
    Eigen::Matrix<double, 3, 6> J;
    const double h = 1e-6;
    const Eigen::Vector3d vb = q.conjugate() * v;
    for (int i = 0; i < 6; ++i) {
        Eigen::Matrix<double, 6, 1> d = Eigen::Matrix<double, 6, 1>::Zero();
        d(i) = h;
        const Eigen::Vector3d th = d.head<3>();
        const Eigen::Quaterniond qt = th.norm() > 0 ? Eigen::Quaterniond(Eigen::AngleAxisd(th.norm(), th.normalized())) * q : q;
        J.col(i) = (qt.conjugate() * (v + d.tail<3>()) - vb) / h;
    }
    Eigen::Matrix<double, 9, 9> A = Eigen::Matrix<double, 9, 9>::Random();
    const Eigen::Matrix<double, 9, 9> C = A * A.transpose();
    const Eigen::Matrix3d want = J * C.block<6, 6>(3, 3) * J.transpose();
    const Eigen::Matrix3d got = vio::body_velocity_covariance(q, v, C);
    const double err = (got - want).norm() / want.norm();
    check(err < 1e-5, "body velocity covariance matches the numerical Jacobian", err);
}

}  // namespace

int main() {
    test_crc();
    test_frame();
    test_body_velocity_covariance();
    return failures == 0 ? 0 : 1;
}
