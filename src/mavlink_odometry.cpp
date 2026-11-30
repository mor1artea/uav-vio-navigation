#include "vio/mavlink_odometry.h"

#include <cmath>
#include <cstring>
#include <limits>

namespace vio {

uint16_t mavlink_crc(const uint8_t* data, size_t n, uint16_t crc) {
    for (size_t i = 0; i < n; ++i) {
        uint8_t tmp = data[i] ^ static_cast<uint8_t>(crc & 0xff);
        tmp ^= static_cast<uint8_t>(tmp << 4);
        crc = static_cast<uint16_t>((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4));
    }
    return crc;
}

namespace {

void put_float(std::vector<uint8_t>& b, double x) {
    const float f = static_cast<float>(x);
    uint8_t raw[4];
    std::memcpy(raw, &f, 4);  // MAVLink is little endian, as every target we build for
    b.insert(b.end(), raw, raw + 4);
}

void put_upper(std::vector<uint8_t>& b, const Eigen::Matrix<double, 6, 6>& C, bool valid) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (int i = 0; i < 6; ++i)
        for (int j = i; j < 6; ++j) put_float(b, (!valid && i == 0 && j == 0) ? nan : C(i, j));
}

}  // namespace

std::vector<uint8_t> pack_odometry_payload(const OdometryMessage& m) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::vector<uint8_t> b;
    b.reserve(233);
    for (int i = 0; i < 8; ++i) b.push_back(static_cast<uint8_t>(m.time_usec >> (8 * i)));
    for (int i = 0; i < 3; ++i) put_float(b, m.position_valid ? m.p(i) : nan);
    put_float(b, m.q.w());
    put_float(b, m.q.x());
    put_float(b, m.q.y());
    put_float(b, m.q.z());
    for (int i = 0; i < 3; ++i) put_float(b, m.velocity_valid ? m.v_body(i) : nan);
    for (int i = 0; i < 3; ++i) put_float(b, m.rates(i));
    put_upper(b, m.pose_cov, m.position_valid);
    put_upper(b, m.vel_cov, m.velocity_valid);
    b.push_back(kMavFrameLocalFrd);
    b.push_back(kMavFrameBodyFrd);
    b.push_back(m.reset_counter);    // extensions, in declaration order
    b.push_back(kMavEstimatorVio);
    b.push_back(static_cast<uint8_t>(m.quality));
    return b;
}

std::vector<uint8_t> mavlink2_frame(uint32_t msgid, uint8_t crc_extra, std::vector<uint8_t> payload,
                                    uint8_t seq, uint8_t sysid, uint8_t compid) {
    while (payload.size() > 1 && payload.back() == 0) payload.pop_back();  // MAVLink 2 truncation
    std::vector<uint8_t> f = {0xFD, static_cast<uint8_t>(payload.size()), 0, 0, seq, sysid, compid,
                              static_cast<uint8_t>(msgid), static_cast<uint8_t>(msgid >> 8),
                              static_cast<uint8_t>(msgid >> 16)};
    f.insert(f.end(), payload.begin(), payload.end());
    uint16_t crc = mavlink_crc(f.data() + 1, f.size() - 1);
    crc = mavlink_crc(&crc_extra, 1, crc);
    f.push_back(static_cast<uint8_t>(crc & 0xff));
    f.push_back(static_cast<uint8_t>(crc >> 8));
    return f;
}

Eigen::Matrix3d body_velocity_covariance(const Eigen::Quaterniond& q, const Eigen::Vector3d& v,
                                         const Eigen::Matrix<double, 9, 9>& C) {
    Eigen::Matrix3d vx;
    vx << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
    const Eigen::Matrix3d Rt = q.toRotationMatrix().transpose();
    Eigen::Matrix<double, 3, 6> J;  // over [theta, v]
    J << Rt * vx, Rt;
    return J * C.block<6, 6>(3, 3) * J.transpose();
}

}  // namespace vio
