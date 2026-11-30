// MAVLink 2 ODOMETRY (message 331) for ArduPilot ExtNav, as docs/ARDUPILOT_SETUP.md sections 3 and 5
// describe it. No MAVLink library: the message is packed by hand (field order by size, extensions
// after), with the X.25 checksum and CRC_EXTRA 91, and the trailing zero bytes of the payload cut
// as MAVLink 2 requires. tools/check_odometry.py decodes the output with pymavlink.
//
// What is sent:
//   time_usec       estimate time, us
//   x, y, z         IMU position, NED, m; NaN when the position is not valid (LOST)
//   q               body FRD -> NED, w x y z
//   vx, vy, vz      velocity in body FRD, m/s; NaN when the velocity is not valid
//   roll/pitch/yawspeed  gyro minus bias, body, rad/s
//   pose_covariance upper triangle (row major) of the 6x6 covariance of [p, theta]
//                   (ordinary errors, Filter::ordinary_covariance); first element NaN when invalid
//   velocity_covariance  upper triangle of the 6x6 covariance of [v_body, rates]: v_body from the
//                   [theta, v] covariance with v_body = R^T v; rates from the gyro bias variance
//                   plus the white noise averaged over the rate window
//   frame_id 20 (MAV_FRAME_LOCAL_FRD), child_frame_id 12 (MAV_FRAME_BODY_FRD): the only pair
//                   ArduPilot 4.6.3 accepts
//   reset_counter   caller's counter (ArduPilot resets its horizontal position when it changes)
//   estimator_type  3 (MAV_ESTIMATOR_TYPE_VIO)
//   quality         -1 LOST, otherwise the monitor score (0..100)

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstdint>
#include <vector>

namespace vio {

struct OdometryMessage {
    uint64_t time_usec = 0;
    Eigen::Vector3d p = Eigen::Vector3d::Zero();       // NED
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();  // body FRD -> NED
    Eigen::Vector3d v_body = Eigen::Vector3d::Zero();
    Eigen::Vector3d rates = Eigen::Vector3d::Zero();
    Eigen::Matrix<double, 6, 6> pose_cov = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 6> vel_cov = Eigen::Matrix<double, 6, 6>::Zero();
    bool position_valid = false;
    bool velocity_valid = false;
    uint8_t reset_counter = 0;
    int8_t quality = -1;
};

constexpr uint32_t kMavOdometryId = 331;
constexpr uint8_t kMavOdometryCrcExtra = 91;
constexpr uint8_t kMavFrameLocalFrd = 20;
constexpr uint8_t kMavFrameBodyFrd = 12;
constexpr uint8_t kMavEstimatorVio = 3;
constexpr uint8_t kMavCompVio = 197;  // MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY

// CRC-16/MCRF4XX (X.25 as MAVLink uses it), seed 0xFFFF.
uint16_t mavlink_crc(const uint8_t* data, size_t n, uint16_t crc = 0xFFFF);

// The 233-byte payload (before the trailing zeros are cut).
std::vector<uint8_t> pack_odometry_payload(const OdometryMessage& m);

// A whole MAVLink 2 frame: 0xFD, len, flags 0 0, seq, sysid, compid, msgid (3 bytes), payload, CRC.
std::vector<uint8_t> mavlink2_frame(uint32_t msgid, uint8_t crc_extra, std::vector<uint8_t> payload,
                                    uint8_t seq, uint8_t sysid, uint8_t compid);

// Velocity in the body frame and its covariance from [p, theta, v] (Filter::ordinary_covariance),
// theta a world-frame attitude error: v_body = R^T v, d v_body = R^T ([v]x dtheta + dv).
Eigen::Matrix3d body_velocity_covariance(const Eigen::Quaterniond& q, const Eigen::Vector3d& v_world,
                                         const Eigen::Matrix<double, 9, 9>& C);

}  // namespace vio
