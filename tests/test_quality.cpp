// Quality monitor checks on scripted signals (vio/quality.h):
//   - state machine: starts DEGRADED, GOOD after 5 good frames, DEGRADED on one bad frame, LOST after
//     2 s without a good frame or after a 3 s gap without frames, back to GOOD only after 5 good frames;
//   - velocity sigma: DEGRADED above 0.9 m/s, LOST above 2 m/s or NaN;
//   - the inlier ratio is checked only with enough tracks;
//   - output: position valid unless LOST, velocity NaN above 0.9 m/s, a huge position covariance
//     passed with a valid position and no change of state, a NaN or non-positive one forces LOST;
//   - low excitation flag (E1): set on a constant circle and a straight leg, not on S-turns, not below
//     the speed limit;
//   - IMU window: rate and largest gap;
//   - caps: no landmark and almost no tracks used for 1 s, or an old landmark, hold the state at
//     DEGRADED without making it LOST; not while still, not before 1 s of updates.

#include "vio/quality.h"

#include <cmath>
#include <cstdio>
#include <utility>
#include <vector>

namespace {

int failures = 0;

void check(bool ok, const char* what, double value = 0) {
    std::printf("%s %-70s %.3g\n", ok ? "ok  " : "FAIL", what, value);
    if (!ok) ++failures;
}

using vio::QualityState;

constexpr vio::Timestamp kFrame = 300'000'000;  // update frames every 0.3 s

vio::FrameSignals good_frame(vio::Timestamp t, double sigma_v = 0.2) {
    vio::FrameSignals s;
    s.t = t;
    s.features = 100;
    s.cells = 40;
    s.tracked_ratio = 0.9;
    s.msckf_used = 30;
    s.msckf_rejected = 2;
    s.imu_rate_hz = 200;
    s.imu_gap_ms = 5;
    s.speed = 10;
    s.C_vel = Eigen::Matrix3d::Identity() * sigma_v * sigma_v;
    return s;
}

vio::FrameSignals blind_frame(vio::Timestamp t) {
    vio::FrameSignals s = good_frame(t);
    s.features = 0;
    s.cells = 0;
    s.msckf_used = 0;
    s.msckf_rejected = 0;
    return s;
}

void test_state_machine() {
    vio::QualityConfig cfg;
    vio::QualityMonitor m(cfg);
    vio::Timestamp t = 0;
    QualityState st{};
    for (int i = 0; i < 4; ++i) st = m.update(good_frame(t += kFrame)).state;
    check(st == QualityState::DEGRADED, "4 good frames after the start: still DEGRADED");
    const vio::QualityResult r5 = m.update(good_frame(t += kFrame));
    check(r5.state == QualityState::GOOD && r5.score >= 50 && r5.score <= 100, "5th good frame: GOOD, score 50-100",
          r5.score);
    const vio::QualityResult bad = m.update(blind_frame(t += kFrame));
    check(bad.state == QualityState::DEGRADED && bad.score >= 10 && bad.score <= 49 &&
              bad.fails == (vio::FAIL_FEATURES | vio::FAIL_CELLS),
          "one frame without features: DEGRADED, score 10-49, fails features and cells", bad.score);
    // 2 s without a good frame: the last good one was 0.3 s before the blind frame above.
    int n_bad = 1;
    while (m.update(blind_frame(t += kFrame)).state != QualityState::LOST) ++n_bad;
    const double lost_after = (n_bad + 1) * 0.3;
    check(lost_after > 2.0 && lost_after < 2.0 + 0.31, "LOST once no good frame for more than 2 s (s)",
          lost_after);
    for (int i = 0; i < 4; ++i) st = m.update(good_frame(t += kFrame)).state;
    check(st == QualityState::LOST, "4 good frames after LOST: still LOST");
    const vio::QualityResult back = m.update(good_frame(t += kFrame));
    check(back.state == QualityState::RECOVERING && back.score == -1, "5th good frame: RECOVERING (nothing sent yet)");
    int n_rec = 0;
    while (m.update(good_frame(t += kFrame)).state == QualityState::RECOVERING) ++n_rec;
    // 10 frames with visual updates (the first one counted on entry) and 2 s: 9 more frames, 2.7 s.
    check(n_rec == 8, "GOOD after 10 frames with visual updates and at least 2 s in RECOVERING", n_rec + 1);
    const vio::QualityResult gap = m.update(good_frame(t += 3'000'000'000));
    check(gap.state == QualityState::LOST, "a good frame after a 3 s gap without frames: LOST");
}

void test_velocity_sigma() {
    vio::QualityConfig cfg;
    vio::QualityMonitor m(cfg);
    vio::Timestamp t = 0;
    for (int i = 0; i < 6; ++i) m.update(good_frame(t += kFrame));
    const vio::QualityResult d = m.update(good_frame(t += kFrame, 0.95));
    check(d.state == QualityState::DEGRADED && std::abs(d.sigma_v - 0.95) < 1e-9,
          "velocity sigma 0.95 m/s on good frames: DEGRADED", d.sigma_v);
    // The worst direction counts, not only the axes.
    vio::FrameSignals diag = good_frame(t += kFrame);
    diag.C_vel << 0.5, 0.45, 0, 0.45, 0.5, 0, 0, 0, 0.01;  // axes 0.71 m/s, along x+y 0.97 m/s
    const vio::QualityResult dd = m.update(diag);
    check(dd.state == QualityState::DEGRADED && dd.sigma_v > 0.96, "largest direction counts (axes 0.71, diagonal 0.97)",
          dd.sigma_v);
    const vio::QualityResult l = m.update(good_frame(t += kFrame, 2.1));
    check(l.state == QualityState::LOST && l.score == -1, "velocity sigma 2.1 m/s: LOST");
    int n = 0;
    while (m.update(good_frame(t += kFrame)).state != QualityState::GOOD) ++n;
    check(n == 13, "back to GOOD on the 14th good frame (5 to leave LOST, 9 more in RECOVERING)", n + 1);
    // DEGRADED at the edge of LOST, every check failing: the score stays at the floor.
    vio::QualityConfig cf;
    cf.score_floor = 20;
    vio::QualityMonitor mf(cf);
    vio::FrameSignals worst = blind_frame(kFrame);
    worst.joint_rejected = true;
    worst.speed = 30;
    worst.C_vel = Eigen::Matrix3d::Identity() * 1.99 * 1.99;
    const vio::QualityResult w = mf.update(worst);
    check(w.state == QualityState::DEGRADED && w.score == 20, "DEGRADED score never below the floor (20 here)",
          w.score);
    vio::FrameSignals nan_v = good_frame(t += kFrame);
    nan_v.C_vel(0, 0) = NAN;
    check(m.update(nan_v).state == QualityState::LOST, "NaN velocity covariance: LOST");
}

void test_inlier_ratio() {
    vio::QualityConfig cfg;
    vio::QualityMonitor m(cfg);
    vio::FrameSignals few = good_frame(kFrame);
    few.msckf_used = 2;
    few.msckf_rejected = 6;  // 25 % inliers, but only 8 tracks
    check(m.update(few).fails == 0, "8 tracks with 25 % inliers: ratio not checked");
    vio::FrameSignals many = good_frame(2 * kFrame);
    many.msckf_used = 10;
    many.msckf_rejected = 10;
    check(m.update(many).fails == vio::FAIL_INLIERS, "20 tracks with 50 % inliers: fails");
}

void test_output() {
    vio::QualityConfig cfg;
    vio::QualityMonitor m(cfg);
    vio::Timestamp t = 0;
    vio::QualityResult q;
    for (int i = 0; i < 5; ++i) q = m.update(good_frame(t += kFrame));
    const Eigen::Matrix3d huge = Eigen::Matrix3d::Identity() * 1e6;  // 1 km sigma
    vio::OutputDecision o = vio::decide_output(q, m, huge, cfg);
    check(q.state == QualityState::GOOD && o.position_valid && o.velocity_valid && o.quality == q.score,
          "GOOD with a 1 km position sigma: position and velocity sent, state unchanged");
    q = m.update(good_frame(t += kFrame, 1.0));
    o = vio::decide_output(q, m, Eigen::Matrix3d::Identity(), cfg);
    check(q.state == QualityState::DEGRADED && o.position_valid && !o.velocity_valid,
          "velocity sigma 1.0 m/s: position sent, velocity NaN");
    q = m.update(good_frame(t += kFrame));
    Eigen::Matrix3d bad = Eigen::Matrix3d::Identity();
    bad(1, 1) = NAN;
    o = vio::decide_output(q, m, bad, cfg);
    check(q.state == QualityState::LOST && !o.position_valid && !o.velocity_valid && o.quality == -1,
          "NaN in the position covariance: LOST, nothing valid, quality -1");
    q = m.update(good_frame(t += kFrame));
    check(q.state == QualityState::LOST, "the forced LOST is kept until 5 good frames");
    Eigen::Matrix3d neg = Eigen::Matrix3d::Identity();
    neg(2, 2) = -1;
    vio::QualityMonitor m2(cfg);
    q = m2.update(good_frame(kFrame));
    o = vio::decide_output(q, m2, neg, cfg);
    check(!o.position_valid && q.state == QualityState::LOST, "negative position variance: LOST");
    check(std::abs(vio::poserr_463(Eigen::Matrix3d::Identity() * 4.3 * 4.3) - 10.0) < 0.15,
          "posErr 4.6.3 reaches 10 m at sigma 4.3 m on all axes", vio::poserr_463(Eigen::Matrix3d::Identity() * 18.49));
}

// Runs 15 s of flight at 10 m/s with the given world acceleration and velocity direction.
bool excitation_flag(double speed, double a_lat_amplitude, double period_s, bool constant_turn) {
    vio::QualityConfig cfg;
    vio::ExcitationMonitor e(cfg);
    const Eigen::Vector3d down(0, 0, 1);
    vio::ExcitationMonitor::Result r;
    for (int i = 0; i <= 50; ++i) {
        const double t = i * 0.3;
        const double heading = constant_turn ? t * 0.2 : 0;  // rad
        const Eigen::Vector3d dir(std::cos(heading), std::sin(heading), 0);
        const Eigen::Vector3d lat = down.cross(dir);
        const double a = constant_turn ? a_lat_amplitude : a_lat_amplitude * std::sin(2 * M_PI * t / period_s);
        r = e.add(static_cast<vio::Timestamp>(t * 1e9), a * lat + Eigen::Vector3d(0.05, -0.05, 0.1),
                  speed * dir, down);
    }
    return r.flag;
}

void test_excitation() {
    check(excitation_flag(10, 0.0, 1, false), "straight leg at constant speed: low excitation flag");
    check(excitation_flag(10, 2.0, 1, true), "constant circle, 2 m/s^2 sideways: flag");
    check(!excitation_flag(10, 2.0, 8, false), "S-turns, +-2 m/s^2 sideways every 8 s: no flag");
    check(!excitation_flag(2, 0.0, 1, false), "2 m/s, below the speed limit: no flag");
}

void test_imu_window() {
    std::vector<vio::ImuSample> imu;
    for (int i = 0; i <= 200; ++i) {
        if (i > 100 && i < 110) continue;  // 50 ms gap
        vio::ImuSample s;
        s.t = static_cast<vio::Timestamp>(i) * 5'000'000;
        s.accel = Eigen::Vector3d(0, 0, -9.81);
        imu.push_back(s);
    }
    const vio::ImuWindow w = vio::summarize_imu(imu, 0, 1'000'000'000);
    check(std::abs(w.max_gap_ms - 50) < 1e-6 && std::abs(w.rate_hz - 191) < 1e-6 &&
              std::abs(w.mean_accel.z() + 9.81) < 1e-9,
          "IMU window: 191 samples in 1 s, largest gap 50 ms", w.max_gap_ms);
    const vio::ImuWindow end = vio::summarize_imu(imu, 900'000'000, 1'100'000'000);
    check(std::abs(end.max_gap_ms - 100) < 1e-6, "IMU stopped 100 ms before the window end: gap 100 ms",
          end.max_gap_ms);
}

void test_cap_few_tracks() {
    vio::QualityConfig cfg;
    vio::QualityMonitor m(cfg);
    vio::Timestamp t = 0;
    auto few = [&](bool still) {
        vio::FrameSignals f = good_frame(t += kFrame);  // passes every check
        f.msckf_used = f.msckf_rejected = 0;            // but no track used, no landmark
        f.still = still;
        return m.update(f);
    };
    vio::QualityResult r;
    for (int i = 0; i < 3; ++i) r = few(false);  // 0.9 s: the window is not full yet
    const bool early_free = r.caps == 0;
    for (int i = 0; i < 10; ++i) r = few(true);  // standing still: off
    const bool still_free = r.caps == 0 && r.state == QualityState::GOOD;
    for (int i = 0; i < 5; ++i) r = few(false);  // 1.2 s of updates after the still period
    check(early_free && still_free && r.caps == vio::CAP_FEW_TRACKS && r.state == QualityState::DEGRADED &&
              r.score >= cfg.score_floor,
          "no landmark, no tracks for 1 s: DEGRADED (not before 1 s, not while still)");
    for (int i = 0; i < 20; ++i) r = few(false);
    check(r.state == QualityState::DEGRADED, "10 s more of it: still DEGRADED, not LOST");
    vio::FrameSignals lm = good_frame(t += kFrame);
    lm.msckf_used = 0;
    lm.landmarks = 4;
    lm.landmark_used = 4;  // the landmarks are what the visual update uses now
    int n = 1;
    while (m.update(lm).state != QualityState::GOOD && n < 20) {
        lm.t = t += kFrame;
        ++n;
    }
    check(n == 5, "with landmarks in the state: GOOD again after 5 frames", n);
}

void test_cap_old_landmarks() {
    vio::QualityConfig cfg;
    cfg.old_landmark_age_s = 60;
    vio::QualityMonitor m(cfg);
    vio::Timestamp t = 0;
    vio::QualityResult r;
    for (int i = 0; i < 6; ++i) {
        vio::FrameSignals f = good_frame(t += kFrame);
        f.landmarks = 10;
        f.oldest_landmark_age_s = 59;
        r = m.update(f);
    }
    const bool young_good = r.state == QualityState::GOOD;
    vio::FrameSignals f = good_frame(t += kFrame);
    f.landmarks = 10;
    f.oldest_landmark_age_s = 61;
    r = m.update(f);
    check(young_good && r.caps == vio::CAP_OLD_LANDMARKS && r.state == QualityState::DEGRADED,
          "oldest landmark 61 s with a 60 s limit: DEGRADED (59 s: GOOD)");
}

void test_cap_velocity_unobserved() {
    // sigma_v^2 growing at 0.6 x accel_noise_density^2 per s (the synthetic 5 km leg at constant speed
    // grows at about that rate) against one that stays bounded with some wobble (figure eight).
    vio::QualityConfig cfg;  // window 60 s, limit 0.2, density 0.04
    const double q = cfg.accel_noise_density * cfg.accel_noise_density;
    auto run = [&](auto var_at, double seconds, int still_at = -1) {
        vio::QualityMonitor m(cfg);
        vio::QualityResult r;
        double first_cap = -1;
        const int n = static_cast<int>(seconds / 0.3);
        for (int i = 1; i <= n; ++i) {
            const double t = 0.3 * i;
            vio::FrameSignals f = good_frame(i * kFrame, std::sqrt(var_at(t)));
            f.still = i == still_at;
            r = m.update(f);
            if (first_cap < 0 && (r.caps & vio::CAP_VEL_UNOBSERVED)) first_cap = t;
        }
        return std::make_pair(r, first_cap);
    };
    const auto [grow, t_grow] = run([&](double t) { return 0.08 + 0.6 * q * t; }, 120);
    check(t_grow >= 59.9 && t_grow < 61 && (grow.caps & vio::CAP_VEL_UNOBSERVED) &&
              grow.state == QualityState::DEGRADED && std::abs(grow.vel_var_growth - 0.6) < 0.01,
          "velocity variance growing like dead reckoning for 60 s: DEGRADED", t_grow);
    const auto [flat, t_flat] = run([&](double t) { return 0.08 + 0.01 * std::sin(0.5 * t); }, 300);
    check(t_flat < 0 && flat.state == QualityState::GOOD, "bounded velocity variance: no cap in 300 s", t_flat);
    const auto [reset, t_reset] = run([&](double t) { return 0.08 + 0.6 * q * t; }, 100, 200);  // still at 60 s
    check(t_reset < 0 && reset.state == QualityState::GOOD, "a still frame restarts the 60 s window", t_reset);
}

void test_frozen_and_lockout() {
    vio::QualityConfig cfg;
    {
        vio::QualityMonitor m(cfg);
        vio::QualityResult r;
        vio::Timestamp t = 0;
        for (int i = 0; i < 6; ++i) {
            vio::FrameSignals f = good_frame(t += kFrame);
            f.image_motion_px = 12.0;
            f.common_features = 60;
            r = m.update(f);
        }
        const bool moving_good = r.state == QualityState::GOOD && r.fails == 0;
        vio::FrameSignals f = good_frame(t += kFrame);
        f.image_motion_px = 0.0;  // the same pixels again
        f.common_features = 60;
        r = m.update(f);
        check(moving_good && (r.fails & vio::FAIL_FROZEN) && r.state == QualityState::DEGRADED,
              "frozen image (features did not move at all): failed frame", r.fails);
        f.t = t += kFrame;
        f.image_motion_px = 0.05;  // hover: sub-pixel motion is still a live image
        r = m.update(f);
        check(!(r.fails & vio::FAIL_FROZEN), "0.05 px motion (hover): not frozen", r.fails);
    }
    {
        // Every tested track rejected, update after update (the state drifted away from the images).
        vio::QualityMonitor m(cfg);
        vio::QualityResult r;
        vio::Timestamp t = 0;
        for (int i = 0; i < 6; ++i) r = m.update(good_frame(t += kFrame));
        const bool start_good = r.state == QualityState::GOOD;
        double t_fail = -1, t_lost = -1;
        for (int i = 1; i <= 20; ++i) {
            vio::FrameSignals f = good_frame(t += kFrame);
            f.msckf_used = 0;
            f.msckf_rejected = i % 3 == 0 ? 0 : 4;  // fewer than min_tracks_for_ratio: no inlier check
            r = m.update(f);
            if (t_fail < 0 && (r.fails & vio::FAIL_VISUAL_REJECTED)) t_fail = 0.3 * i;
            if (t_lost < 0 && r.state == QualityState::LOST) t_lost = 0.3 * i;
        }
        check(start_good && t_fail > 0.9 && t_fail < 1.6 && t_lost > 2.9 && t_lost < 3.6,
              "every track rejected: failed after 1 s, LOST about 2 s later", t_lost);
        vio::FrameSignals f = good_frame(t += kFrame);
        r = m.update(f);
        check(!(r.fails & vio::FAIL_VISUAL_REJECTED), "one accepted update ends the lock-out", r.fails);
    }
}

}  // namespace

// RECOVERING (quality.h): GOOD -> DEGRADED -> LOST -> RECOVERING -> GOOD, and every way back to LOST.
void test_recovering() {
    vio::QualityConfig cfg;
    auto lost_monitor = [&](vio::QualityMonitor& m, vio::Timestamp& t) {
        for (int i = 0; i < 6; ++i) m.update(good_frame(t += kFrame));
        while (m.update(blind_frame(t += kFrame)).state != QualityState::LOST) {
        }
    };
    {
        vio::QualityMonitor m(cfg);
        vio::Timestamp t = 0;
        std::vector<QualityState> path;
        auto note = [&](QualityState s) {
            if (path.empty() || path.back() != s) path.push_back(s);
        };
        for (int i = 0; i < 6; ++i) note(m.update(good_frame(t += kFrame)).state);
        for (int i = 0; i < 10; ++i) note(m.update(blind_frame(t += kFrame)).state);
        vio::QualityResult q;
        bool sent_in_recovering = false;
        for (int i = 0; i < 20; ++i) {
            q = m.update(good_frame(t += kFrame));
            note(q.state);
            if (q.state == QualityState::RECOVERING) {
                const vio::OutputDecision o = vio::decide_output(q, m, Eigen::Matrix3d::Identity(), cfg);
                sent_in_recovering |= o.position_valid || o.velocity_valid || o.quality != -1;
            }
        }
        const std::vector<QualityState> want = {QualityState::DEGRADED, QualityState::GOOD, QualityState::DEGRADED,
                                                QualityState::LOST, QualityState::RECOVERING, QualityState::GOOD};
        check(path == want, "path GOOD -> DEGRADED -> LOST -> RECOVERING -> GOOD", static_cast<double>(path.size()));
        check(!sent_in_recovering, "RECOVERING: nothing sent (position and velocity NaN, quality -1)");
    }
    {   // a failed frame in RECOVERING: back to LOST, and the count starts again
        vio::QualityMonitor m(cfg);
        vio::Timestamp t = 0;
        lost_monitor(m, t);
        for (int i = 0; i < 7; ++i) m.update(good_frame(t += kFrame));
        const bool was_recovering = m.state() == QualityState::RECOVERING;
        vio::FrameSignals few = good_frame(t += kFrame);
        few.features = 5;
        const bool relost = m.update(few).state == QualityState::LOST;
        int n = 0;
        while (m.update(good_frame(t += kFrame)).state != QualityState::GOOD && n < 100) ++n;
        check(was_recovering && relost && n == 13, "a failed frame in RECOVERING: LOST, then 5 + 9 good frames again",
              n + 1);
    }
    {   // velocity sigma above the DEGRADED limit in RECOVERING: LOST
        vio::QualityMonitor m(cfg);
        vio::Timestamp t = 0;
        lost_monitor(m, t);
        for (int i = 0; i < 6; ++i) m.update(good_frame(t += kFrame));
        check(m.update(good_frame(t += kFrame, 1.0)).state == QualityState::LOST, "sigma 1.0 m/s in RECOVERING: LOST");
    }
    {   // no accepted visual update (the frames pass, but nothing is fused): stays in RECOVERING
        vio::QualityMonitor m(cfg);
        vio::Timestamp t = 0;
        lost_monitor(m, t);
        vio::QualityResult q;
        for (int i = 0; i < 40; ++i) {
            vio::FrameSignals f = good_frame(t += kFrame);
            f.msckf_used = 0;
            f.msckf_rejected = 0;
            q = m.update(f);
        }
        const bool held = q.state == QualityState::RECOVERING;
        vio::FrameSignals lm = good_frame(t += kFrame);
        lm.msckf_used = 0;
        lm.msckf_rejected = 0;
        lm.landmark_used = 4;  // landmark updates count as visual updates
        int n = 1;
        while (m.update(lm).state == QualityState::RECOVERING && n < 100) {
            lm.t = t += kFrame;
            ++n;
        }
        check(held && n == 10, "12 s without a fused track: still RECOVERING; 10 landmark frames then GOOD", n);
    }
    {   // a growing velocity sigma: not converging, held in RECOVERING until it comes down
        vio::QualityMonitor m(cfg);
        vio::Timestamp t = 0;
        lost_monitor(m, t);
        double sig = 0.3;
        vio::QualityResult q;
        for (int i = 0; i < 30; ++i) q = m.update(good_frame(t += kFrame, sig += 0.015));
        const bool held = q.state == QualityState::RECOVERING;
        int n = 0;
        while (m.update(good_frame(t += kFrame, 0.3)).state == QualityState::RECOVERING && n < 100) ++n;
        check(held && n == 0, "sigma growing 0.3 -> 0.75 m/s: held in RECOVERING; back to 0.3: GOOD", q.sigma_v);
    }
    {   // a recovery restart: at least 4 s in RECOVERING
        vio::QualityMonitor m(cfg);
        vio::Timestamp t = 0;
        lost_monitor(m, t);
        m.note_restart();
        vio::Timestamp t_rec = -1;
        QualityState st{};
        int n = 0;
        while ((st = m.update(good_frame(t += kFrame)).state) != QualityState::GOOD && n < 100) {
            if (st == QualityState::RECOVERING && t_rec < 0) t_rec = t;
            ++n;
        }
        const double s_rec = (t - t_rec) * 1e-9;
        check(s_rec >= 4.0 && s_rec < 4.0 + 0.31, "after a recovery restart: GOOD after 4 s in RECOVERING (s)", s_rec);
        // and the next episode without a restart takes 2.7 s again (the flag is cleared)
        lost_monitor(m, t);
        n = 0;
        while (m.update(good_frame(t += kFrame)).state != QualityState::GOOD && n < 100) ++n;
        check(n == 13, "the next episode without restart: the normal 5 + 9 frames", n + 1);
    }
    {   // a restart while GOOD (the pipeline restarts only in a lock-out, but the monitor must not
        // keep sending): LOST at once
        vio::QualityMonitor m(cfg);
        vio::Timestamp t = 0;
        for (int i = 0; i < 6; ++i) m.update(good_frame(t += kFrame));
        m.note_restart();
        check(m.state() == QualityState::LOST, "note_restart while GOOD: LOST");
    }
    {   // an unusable covariance in RECOVERING: LOST
        vio::QualityMonitor m(cfg);
        vio::Timestamp t = 0;
        lost_monitor(m, t);
        vio::QualityResult q;
        for (int i = 0; i < 6; ++i) q = m.update(good_frame(t += kFrame));
        Eigen::Matrix3d bad = Eigen::Matrix3d::Identity();
        bad(0, 0) = NAN;
        const vio::OutputDecision o = vio::decide_output(q, m, bad, cfg);
        check(q.state == QualityState::LOST && m.state() == QualityState::LOST && !o.position_valid,
              "NaN position covariance in RECOVERING: LOST");
    }
    {   // repeated losses: each episode goes through RECOVERING
        vio::QualityMonitor m(cfg);
        vio::Timestamp t = 0;
        int episodes = 0, recovered_through = 0;
        for (int e = 0; e < 5; ++e) {
            lost_monitor(m, t);
            ++episodes;
            bool seen_rec = false;
            QualityState st{};
            int n = 0;
            while ((st = m.update(good_frame(t += kFrame)).state) != QualityState::GOOD && n++ < 100)
                seen_rec |= st == QualityState::RECOVERING;
            recovered_through += seen_rec;
        }
        check(recovered_through == episodes, "5 losses in a row: each one through RECOVERING", recovered_through);
    }
    {   // switched off: the earlier behaviour (GOOD on the 5th good frame)
        vio::QualityConfig off = cfg;
        off.recovering_min_s = 0;
        vio::QualityMonitor m(off);
        vio::Timestamp t = 0;
        lost_monitor(m, t);
        int n = 0;
        while (m.update(good_frame(t += kFrame)).state != QualityState::GOOD && n < 100) ++n;
        check(n == 4, "recovering.min_s 0: GOOD on the 5th good frame (earlier behaviour)", n + 1);
    }
}

int main() {
    test_state_machine();
    test_velocity_sigma();
    test_inlier_ratio();
    test_output();
    test_excitation();
    test_imu_window();
    test_cap_few_tracks();
    test_cap_old_landmarks();
    test_cap_velocity_unobserved();
    test_frozen_and_lockout();
    test_recovering();
    std::printf("%s\n", failures ? "FAILED" : "all passed");
    return failures ? 1 : 0;
}
