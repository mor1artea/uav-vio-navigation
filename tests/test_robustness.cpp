// Input robustness of the filter and the session reader (docs/FULL_VIO_CODE_AUDIT_AND_FIX_REPORT.md):
//   - an update with a non-finite residual or Jacobian is never applied, gated or not (a NaN chi2
//     value used to pass the gate, because NaN > limit is false, and put NaN into the state);
//   - a camera frame whose time stamp is not after the previous frame is ignored by the MSCKF (it
//     used to add a second clone with the same key, so every feature seen there was counted twice);
//   - the session reader refuses non-finite numbers and camera frames with repeated time stamps.

#include "vio/camera_model.h"
#include "vio/filter.h"
#include "vio/msckf.h"
#include "vio/session.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {

int failures = 0;

void check(bool ok, const char* what, double value = 0) {
    std::printf("%s %-62s %.3g\n", ok ? "ok  " : "FAIL", what, value);
    if (!ok) ++failures;
}

const Eigen::Vector3d g_ned(0, 0, 9.81);
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

bool state_finite(const vio::Filter& f) {
    const vio::State& s = f.state();
    return s.p.allFinite() && s.v.allFinite() && s.q.coeffs().allFinite() && s.bg.allFinite() &&
           s.ba.allFinite() && std::isfinite(f.td());
}

vio::Filter started_filter() {
    vio::FilterConfig cfg;
    cfg.imu = {0.004, 0.0002, 0.04, 0.002, 200};
    vio::Filter filter(cfg, g_ned);
    vio::State s0;
    s0.t = 1'000'000'000LL;
    s0.p = Eigen::Vector3d(0, 0, -40);
    s0.v = Eigen::Vector3d(5, 0, 0);
    filter.init_from_state(s0);
    return filter;
}

void test_non_finite_update() {
    for (const bool gate : {true, false}) {
        vio::Filter filter = started_filter();
        const int n = static_cast<int>(filter.covariance().rows());
        Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, n);
        H(0, vio::Filter::P) = 1;
        Eigen::VectorXd r(1);
        r(0) = kNaN;
        const bool applied = filter.update(H, r, Eigen::MatrixXd::Identity(1, 1), gate);
        const bool cov_ok = filter.covariance().allFinite();
        check(!applied && state_finite(filter) && cov_ok,
              gate ? "NaN residual, gated update: not applied, state finite"
                   : "NaN residual, ungated update: not applied, state finite",
              applied);
    }
    vio::Filter filter = started_filter();
    const int n = static_cast<int>(filter.covariance().rows());
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, n);
    H(0, vio::Filter::P) = kNaN;
    Eigen::VectorXd r = Eigen::VectorXd::Ones(1);
    const bool applied = filter.update(H, r, Eigen::MatrixXd::Identity(1, 1), true);
    check(!applied && state_finite(filter) && filter.covariance().allFinite(),
          "NaN Jacobian: not applied, state and covariance finite", applied);
}

void test_repeated_frame() {
    vio::CameraInfo ci;
    ci.model = "equidistant";
    ci.fx = ci.fy = 340, ci.cx = 320, ci.cy = 240;
    ci.distortion = {0, 0, 0, 0};
    ci.width = 640, ci.height = 480;
    const vio::Camera cam(ci);
    Eigen::Matrix4d T_bc = Eigen::Matrix4d::Identity();
    T_bc.block<3, 3>(0, 0) << 0, -1, 0, 1, 0, 0, 0, 0, 1;
    vio::MsckfConfig mcfg;
    vio::Msckf msckf(cam, T_bc, mcfg);
    vio::Filter filter = started_filter();

    vio::CameraFrame frame;
    for (int i = 0; i < 20; ++i) frame.features.push_back({i, Eigen::Vector2d(100 + 20 * i, 120 + 10 * i)});
    vio::Timestamp t = 1'000'000'000LL;
    for (int k = 1; k <= 3; ++k) {
        t += 200'000'000LL;
        vio::ImuSample m;
        m.t = t;
        m.accel = Eigen::Vector3d(0, 0, -9.81);
        filter.add_imu(m);
        frame.t = t;
        msckf.process(filter, frame, false, Eigen::Vector3d::Zero());
    }
    const size_t before = filter.clones().size();
    msckf.process(filter, frame, false, Eigen::Vector3d::Zero());  // the same frame again
    frame.t -= 100'000'000LL;                                       // and one from the past
    msckf.process(filter, frame, false, Eigen::Vector3d::Zero());
    bool unique = true;
    for (size_t i = 1; i < filter.clones().size(); ++i) unique &= filter.clones()[i].key > filter.clones()[i - 1].key;
    check(filter.clones().size() == before && unique,
          "repeated or older camera frame: no second clone with the same key",
          static_cast<double>(filter.clones().size() - before));
}

// A minimal session folder: 3 IMU samples, 2 camera frames (feature file or image list).
std::filesystem::path write_session(const std::string& name, const std::string& imu_rows,
                                    const std::string& cam_file, const std::string& cam_rows) {
    namespace fs = std::filesystem;
    const fs::path root = fs::temp_directory_path() / ("vio_test_robustness_" + name);
    fs::remove_all(root);
    fs::create_directories(root / "mav0" / "imu0");
    fs::create_directories(root / "mav0" / "cam0");
    std::ofstream(root / "mav0" / "imu0" / "data.csv") << "#t,wx,wy,wz,ax,ay,az\n" << imu_rows;
    std::ofstream(root / "mav0" / "imu0" / "sensor.yaml")
        << "gyroscope_noise_density: 0.004\ngyroscope_random_walk: 0.0002\n"
           "accelerometer_noise_density: 0.04\naccelerometer_random_walk: 0.002\nrate_hz: 200\n";
    std::ofstream(root / "mav0" / "cam0" / "sensor.yaml")
        << "intrinsics: [340, 340, 320, 240]\ndistortion_model: equidistant\n"
           "distortion_coefficients: [0, 0, 0, 0]\nresolution: [640, 480]\nrate_hz: 30\n"
           "T_BS:\n  data: [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]\n";
    std::ofstream(root / "mav0" / "cam0" / cam_file) << cam_rows;
    return root;
}

bool loads(const std::filesystem::path& p) {
    try {
        vio::load_session(p.string());
        return true;
    } catch (const std::exception& e) {
        std::printf("     (refused: %s)\n", e.what());
        return false;
    }
}

void test_session_checks() {
    const std::string imu_ok = "1000000000,0,0,0,0,0,-9.81\n1005000000,0,0,0,0,0,-9.81\n1010000000,0,0,0,0,0,-9.81\n";
    const std::string feats = "1000000000,1,100,100\n1033000000,1,101,100\n";
    check(loads(write_session("ok", imu_ok, "features.csv", feats)), "valid session loads");
    const std::string imu_nan = "1000000000,0,0,0,0,0,-9.81\n1005000000,0,nan,0,0,0,-9.81\n1010000000,0,0,0,0,0,-9.81\n";
    check(!loads(write_session("imu_nan", imu_nan, "features.csv", feats)), "IMU sample with NaN refused");
    const std::string feats_inf = "1000000000,1,100,100\n1033000000,1,inf,100\n";
    check(!loads(write_session("feat_inf", imu_ok, "features.csv", feats_inf)), "feature pixel inf refused");
    const std::string images_dup = "1000000000,a.png\n1000000000,b.png\n";
    check(!loads(write_session("img_dup", imu_ok, "data.csv", images_dup)), "image list with a repeated time stamp refused");
}

}  // namespace

int main() {
    test_non_finite_update();
    test_repeated_frame();
    test_session_checks();
    return failures == 0 ? 0 : 1;
}
