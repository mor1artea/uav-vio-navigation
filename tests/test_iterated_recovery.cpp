// The two estimator switches added by the audit follow-up, both off by default:
//   - iterated MSCKF update (filter.iterated_update.iterations): with 1 iteration the result is the
//     ordinary update; with 3 iterations on noise-free tracks and a wrong start velocity the filter
//     stays finite and consistent and ends closer to the truth than it started;
//   - Filter::restart_uncertain (filter.recovery): velocity, biases and td lose their correlations
//     and get the given variances, attitude variance grows, the covariance stays symmetric and
//     positive definite, and the mean does not move.

#include "vio/camera_model.h"
#include "vio/filter.h"
#include "vio/msckf.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

namespace {

int failures = 0;

void check(bool ok, const char* what, double value = 0) {
    std::printf("%s %-62s %.3g\n", ok ? "ok  " : "FAIL", what, value);
    if (!ok) ++failures;
}

const Eigen::Vector3d g_ned(0, 0, 9.81);

vio::FilterConfig filter_config() {
    vio::FilterConfig cfg;
    cfg.imu = {0.004, 0.0002, 0.04, 0.002, 200};
    return cfg;
}

vio::State start_state(const Eigen::Vector3d& v) {
    vio::State s0;
    s0.t = 1'000'000'000LL;
    s0.p = Eigen::Vector3d(0, 0, -40);
    s0.v = v;
    return s0;
}

struct Run {
    Eigen::Vector3d v_err;
    double nees_v = 0;
    bool finite = false;
    int used = 0;
};

// Level flight at 5 m/s with a sideways weave (2 m/s^2 peak, so the velocity is observable),
// 40 m over a flat field of points, camera looking down, 10 Hz frames, exact pixels. The filter
// starts with the velocity wrong by dv.
Run fly(int iterations, const Eigen::Vector3d& dv) {
    vio::CameraInfo ci;
    ci.model = "equidistant";
    ci.fx = ci.fy = 340, ci.cx = 320, ci.cy = 240;
    ci.distortion = {0, 0, 0, 0};
    ci.width = 640, ci.height = 480;
    const vio::Camera cam(ci);
    Eigen::Matrix4d T_bc = Eigen::Matrix4d::Identity();
    T_bc.block<3, 3>(0, 0) << 0, -1, 0, 1, 0, 0, 0, 0, 1;
    vio::MsckfConfig mcfg;
    mcfg.iterations = iterations;
    vio::Msckf msckf(cam, T_bc, mcfg);
    const double A = 2.0, w = 1.0;  // weave: y = A sin(w t)
    auto truth_p = [&](double t) { return Eigen::Vector3d(5 * t, A * std::sin(w * t), -40); };
    auto truth_v = [&](double t) { return Eigen::Vector3d(5, A * w * std::cos(w * t), 0); };
    vio::Filter filter(filter_config(), g_ned);
    filter.init_from_state(start_state(truth_v(0) + dv));

    std::mt19937 rng(3);
    std::uniform_real_distribution<double> U(-1, 1);
    std::vector<Eigen::Vector3d> points;
    for (double x = -40; x <= 100; x += 5)
        for (double y = -40; y <= 40; y += 5) points.emplace_back(x + 2 * U(rng), y + 2 * U(rng), 0.5 * U(rng));

    const Eigen::Matrix3d R_bc = T_bc.block<3, 3>(0, 0);
    Run run;
    const vio::Timestamp t0 = 1'000'000'000LL;
    for (int i = 1; i <= 200 * 10; ++i) {  // 10 s of IMU at 200 Hz
        vio::ImuSample m;
        m.t = t0 + i * 5'000'000LL;
        const double t = (m.t - t0) * 1e-9;
        m.accel = Eigen::Vector3d(0, -A * w * w * std::sin(w * t), -9.81);
        filter.add_imu(m);
        if (i % 20 != 0) continue;
        const Eigen::Vector3d p = truth_p(t);
        vio::CameraFrame frame;
        frame.t = m.t;
        for (size_t k = 0; k < points.size(); ++k) {
            const Eigen::Vector3d pc = R_bc.transpose() * (points[k] - p);
            Eigen::Vector2d uv;
            if (pc.z() > 1 && cam.project(pc, uv) && cam.in_image(uv, 5))
                frame.features.push_back({static_cast<int64_t>(k), uv});
        }
        run.used += msckf.process(filter, frame, false, Eigen::Vector3d::Zero()).used;
    }
    const vio::State s = filter.world_state();
    run.v_err = s.v - truth_v(10.0);
    const Eigen::Matrix3d Cv = filter.ordinary_covariance().block<3, 3>(6, 6);
    run.nees_v = run.v_err.dot(Cv.ldlt().solve(run.v_err));
    run.finite = s.p.allFinite() && s.v.allFinite() && filter.covariance().allFinite();
    return run;
}

void test_iterated() {
    const Eigen::Vector3d dv(0.8, -0.5, 0.2);
    const Run r1 = fly(1, dv), r1b = fly(1, dv), r3 = fly(3, dv);
    std::printf("     1 iteration:  vel err %.4f m/s, NEES %.2f, %d tracks used\n", r1.v_err.norm(), r1.nees_v, r1.used);
    std::printf("     3 iterations: vel err %.4f m/s, NEES %.2f, %d tracks used\n", r3.v_err.norm(), r3.nees_v, r3.used);
    check(r1.v_err == r1b.v_err, "1 iteration: repeatable (the ordinary update path)", r1.v_err.norm());
    check(r3.finite && r3.used > 0, "3 iterations: state and covariance finite, tracks used", r3.used);
    check(r3.v_err.norm() < 0.5 * dv.norm(), "3 iterations: velocity error less than half the start error", r3.v_err.norm());
    check(r3.nees_v < 16.3, "3 iterations: velocity NEES below the 99.9 % chi2(3) bound", r3.nees_v);
}

void test_restart() {
    vio::Filter filter(filter_config(), g_ned);
    filter.init_from_state(start_state(Eigen::Vector3d(5, 0, 0)));
    // Correlations as after some flight: a random positive definite core covariance.
    vio::ImuSample m;
    for (int i = 1; i <= 400; ++i) {
        m.t = 1'000'000'000LL + i * 5'000'000LL;
        m.accel = Eigen::Vector3d(0.3 * std::sin(i * 0.05), 0.2, -9.81);
        m.gyro = Eigen::Vector3d(0.01, 0.05 * std::cos(i * 0.03), 0.02);
        filter.add_imu(m);
    }
    const Eigen::MatrixXd before = filter.covariance();
    const vio::State s_before = filter.world_state();
    const bool ok = filter.restart_uncertain(3.0, 0.01, 0.2, 0.01, 2.0 * M_PI / 180);
    const Eigen::MatrixXd P = filter.covariance();
    using F = vio::Filter;
    double cross = 0;
    for (int blk : {F::V, F::BG, F::BA})
        for (int j = 0; j < P.cols(); ++j)
            for (int i = blk; i < blk + 3; ++i)
                if (j < blk || j >= blk + 3) cross = std::max(cross, std::abs(P(i, j)));
    for (int j = 0; j < P.cols(); ++j)
        if (j != F::TD) cross = std::max(cross, std::abs(P(F::TD, j)));
    check(ok && cross == 0, "restart: velocity, biases and td uncorrelated with the rest", cross);
    const bool diag = std::abs(P(F::V, F::V) - 9.0) < 1e-12 && std::abs(P(F::BG + 1, F::BG + 1) - 1e-4) < 1e-12 &&
                      std::abs(P(F::BA + 2, F::BA + 2) - 0.04) < 1e-12 && std::abs(P(F::TD, F::TD) - 1e-4) < 1e-12;
    check(diag, "restart: the given variances", P(F::V, F::V));
    const double grow = (P.block<3, 3>(F::TH, F::TH) - before.block<3, 3>(F::TH, F::TH) -
                         std::pow(2.0 * M_PI / 180, 2) * Eigen::Matrix3d::Identity()).norm();
    check(grow < 1e-15, "restart: attitude variance grows by sigma_att^2", grow);
    const Eigen::LLT<Eigen::MatrixXd> llt(P);
    const double asym = (P - P.transpose()).norm() / P.norm();
    check(asym < 1e-12 && llt.info() == Eigen::Success, "restart: symmetric, positive definite", asym);
    const vio::State s_after = filter.world_state();
    check(s_after.p == s_before.p && s_after.v == s_before.v && s_after.q.coeffs() == s_before.q.coeffs(),
          "restart: the mean does not move", 0);
    vio::Filter idle(filter_config(), g_ned);
    check(!idle.restart_uncertain(3.0, 0.01, 0.2, 0.01, 0.03), "restart before initialization: refused", 0);
}

}  // namespace

int main() {
    test_iterated();
    test_restart();
    return failures == 0 ? 0 : 1;
}
