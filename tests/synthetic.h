// Synthetic sensor streams for the pipeline and live tests: a body over a flat field of points,
// camera looking down, exact IMU (specific force and rate in body FRD from the analytic motion),
// feature tracks from the true poses, optional pixel noise. NED world, gravity (0, 0, 9.81).
#pragma once

#include "vio/camera_model.h"
#include "vio/pipeline.h"
#include "vio/session.h"

#include <cmath>
#include <functional>
#include <random>
#include <vector>

namespace synth {

struct Motion {
    // Position, velocity, acceleration (world), yaw and yaw rate (level flight: roll = pitch = 0).
    std::function<Eigen::Vector3d(double)> p, v, a;
    std::function<double(double)> yaw, yaw_rate;
};

inline Motion constant_velocity(double speed) {
    return {[=](double t) { return Eigen::Vector3d(speed * t, 0, -40); }, [=](double) { return Eigen::Vector3d(speed, 0, 0); },
            [](double) { return Eigen::Vector3d::Zero(); }, [](double) { return 0.0; }, [](double) { return 0.0; }};
}

// Forward at 5 m/s with a sideways weave y = A sin(w t): changing acceleration.
inline Motion weave(double A = 2.0, double w = 1.0) {
    return {[=](double t) { return Eigen::Vector3d(5 * t, A * std::sin(w * t), -40); },
            [=](double t) { return Eigen::Vector3d(5, A * w * std::cos(w * t), 0); },
            [=](double t) { return Eigen::Vector3d(0, -A * w * w * std::sin(w * t), 0); },
            [](double) { return 0.0; }, [](double) { return 0.0; }};
}

// The weave while the body turns about its vertical axis (yaw = 0.3 sin(0.5 t)).
inline Motion weave_rotating() {
    Motion m = weave();
    m.yaw = [](double t) { return 0.3 * std::sin(0.5 * t); };
    m.yaw_rate = [](double t) { return 0.15 * std::cos(0.5 * t); };
    return m;
}

inline Motion hover() {
    return {[](double) { return Eigen::Vector3d(0, 0, -40); }, [](double) { return Eigen::Vector3d::Zero(); },
            [](double) { return Eigen::Vector3d::Zero(); }, [](double) { return 0.0; }, [](double) { return 0.0; }};
}

inline Eigen::Quaterniond attitude(const Motion& m, double t) {
    return Eigen::Quaterniond(Eigen::AngleAxisd(m.yaw(t), Eigen::Vector3d::UnitZ()));
}

inline vio::CameraInfo camera_info() {
    vio::CameraInfo ci;
    ci.model = "equidistant";
    ci.fx = ci.fy = 340, ci.cx = 320, ci.cy = 240;
    ci.distortion = {0, 0, 0, 0};
    ci.width = 640, ci.height = 480;
    ci.rate_hz = 20;
    ci.T_body_cam.block<3, 3>(0, 0) << 0, -1, 0, 1, 0, 0, 0, 0, 1;
    return ci;
}

constexpr vio::Timestamp kT0 = 1'000'000'000LL;

// A session in memory: IMU at 200 Hz, frames at 20 Hz, ground truth at the IMU times.
inline vio::Session make_session(const Motion& m, double duration_s, double pixel_noise = 0.3, unsigned seed = 1,
                                 double td_s = 0) {
    vio::Session s;
    s.camera = camera_info();
    s.gravity_world = Eigen::Vector3d(0, 0, 9.81);
    s.imu_noise = {0.004, 0.0002, 0.04, 0.002, 200};
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> U(-1, 1);
    std::normal_distribution<double> N(0, 1);
    std::vector<Eigen::Vector3d> pts;
    for (double x = -60; x <= 5 * duration_s + 60; x += 5)
        for (double y = -50; y <= 50; y += 5) pts.emplace_back(x + 2 * U(rng), y + 2 * U(rng), 0.5 * U(rng));
    const vio::Camera cam(s.camera);
    const Eigen::Matrix3d R_bc = s.camera.T_body_cam.block<3, 3>(0, 0);
    const int n_imu = static_cast<int>(duration_s * 200);
    for (int i = 0; i <= n_imu; ++i) {
        const double t = i / 200.0;
        const Eigen::Quaterniond q = attitude(m, t);
        vio::ImuSample imu;
        imu.t = kT0 + static_cast<vio::Timestamp>(i) * 5'000'000LL;
        imu.gyro = Eigen::Vector3d(0, 0, m.yaw_rate(t));
        imu.accel = q.conjugate() * (m.a(t) - s.gravity_world);
        s.imu.push_back(imu);
        vio::State g;
        g.t = imu.t;
        g.p = m.p(t);
        g.v = m.v(t);
        g.q = q;
        s.ground_truth.push_back(g);
        if (i % 10 != 0) continue;
        // Camera frame, exposed at t; its stamp is in the camera clock: t - td (td = IMU - camera).
        vio::CameraFrame f;
        f.t = imu.t - static_cast<vio::Timestamp>(td_s * 1e9);
        const Eigen::Matrix3d R_wc = q.toRotationMatrix() * R_bc;
        for (size_t k = 0; k < pts.size(); ++k) {
            const Eigen::Vector3d pc = R_wc.transpose() * (pts[k] - m.p(t));
            Eigen::Vector2d uv;
            if (pc.z() > 1 && cam.project(pc, uv) && cam.in_image(uv, 5))
                f.features.push_back({static_cast<int64_t>(k), uv + pixel_noise * Eigen::Vector2d(N(rng), N(rng))});
        }
        s.frames.push_back(f);
    }
    return s;
}

inline vio::PipelineConfig pipeline_config() {
    vio::PipelineConfig c;
    c.filter.imu = {0.004, 0.0002, 0.04, 0.002, 200};
    c.filter.init_mode = "ground_truth";
    c.quality.accel_noise_density = 0.04;
    c.msckf.pixel_noise = 0.5;
    c.update_stride = 2;  // 10 Hz updates
    return c;
}

inline vio::SensorSetup sensors(const vio::Session& s) {
    vio::SensorSetup ss;
    ss.camera = s.camera;
    ss.gravity_world = s.gravity_world;
    return ss;
}

// Pushes a whole session in time order (the replay order).
inline void push_in_order(vio::Pipeline& p, const vio::Session& s) {
    size_t i = 0, k = 0;
    while (i < s.imu.size() || k < s.frames.size()) {
        if (k == s.frames.size() || (i < s.imu.size() && s.imu[i].t <= s.frames[k].t)) {
            p.push_imu(s.imu[i++]);
        } else {
            vio::InputFrame f;
            f.frame = s.frames[k++];
            p.push_frame(std::move(f));
        }
    }
    p.close_all();
}

}  // namespace synth
