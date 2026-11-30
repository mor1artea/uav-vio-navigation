#include "vio/pipeline.h"

#include "vio/config.h"
#include "vio/imu_propagation.h"

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <cmath>
#include <set>

namespace vio {

PipelineConfig pipeline_config(const YAML::Node& cfg, const ImuNoise& session_noise) {
    PipelineConfig p;
    p.filter = filter_config(cfg, session_noise);
    p.msckf = msckf_config(cfg);
    p.tracker = tracker_config(cfg);
    p.quality = quality_config(cfg);
    p.quality.accel_noise_density = p.filter.imu.accel_noise_density;
    if (cfg["quality"] && cfg["quality"]["enabled"]) p.quality_on = cfg["quality"]["enabled"].as<bool>();
    if (cfg["filter"]["update_stride"]) p.update_stride = std::max(1, cfg["filter"]["update_stride"].as<int>());
    if (cfg["imu"]["td_rate_window_ms"]) p.rate_window_s = cfg["imu"]["td_rate_window_ms"].as<double>() * 1e-3;
    if (cfg["filter"]["zupt"]["image_motion_max_px"])
        p.image_still_px = cfg["filter"]["zupt"]["image_motion_max_px"].as<double>();
    if (const YAML::Node r = cfg["filter"]["recovery"]) {
        RecoveryConfig& rc = p.recovery;
        rc.enabled = r["enabled"].as<bool>(false);
        rc.sigma_vel = r["sigma_vel_m_s"].as<double>(rc.sigma_vel);
        rc.sigma_bg = r["sigma_bg_rad_s"].as<double>(rc.sigma_bg);
        rc.sigma_ba = r["sigma_ba_m_s2"].as<double>(rc.sigma_ba);
        rc.sigma_td = r["sigma_td_ms"].as<double>(rc.sigma_td * 1e3) * 1e-3;
        rc.sigma_att = r["sigma_att_deg"].as<double>(rc.sigma_att * 180 / M_PI) * M_PI / 180;
        rc.cooldown_s = r["cooldown_s"].as<double>(rc.cooldown_s);
        rc.after_lockout_s = r["after_lockout_s"].as<double>(rc.after_lockout_s);
    }
    if (const YAML::Node it = cfg["filter"]["iterated_update"]) {
        const std::string g = it["guard"].as<std::string>("none");
        if (g == "excitation") p.iteration_guard = IterationGuard::EXCITATION;
        else if (g != "none") throw std::runtime_error("filter.iterated_update.guard: none or excitation, not " + g);
        p.iteration_min_accel_change = it["min_accel_change_m_s2"].as<double>(p.iteration_min_accel_change);
    }
    if (const YAML::Node ff = cfg["filter"]["frozen_frames"]) {
        const std::string v = ff.as<std::string>();
        if (v != "skip" && v != "fuse") throw std::runtime_error("filter.frozen_frames: skip or fuse, not " + v);
        p.skip_frozen_frames = v == "skip";
    }
    if (cfg["filter"]["zupt"]["landed"] && cfg["filter"]["zupt"]["landed"]["max_flag_age_s"])
        p.max_flag_age_s = cfg["filter"]["zupt"]["landed"]["max_flag_age_s"].as<double>();
    return p;
}

Pipeline::Pipeline(const PipelineConfig& cfg, const SensorSetup& sensors, InitReference init_ref)
    : cfg_(cfg),
      sensors_(sensors),
      init_ref_(std::move(init_ref)),
      camera_(std::make_unique<Camera>(sensors.camera)),
      filter_(cfg.filter, sensors.gravity_world),
      monitor_(cfg.quality),
      excitation_(cfg.quality) {
    msckf_ = std::make_unique<Msckf>(*camera_, sensors_.camera.T_body_cam, cfg_.msckf);
    tracker_ = std::make_unique<Tracker>(*camera_, cfg_.tracker);
    R_bc_ = sensors_.camera.T_body_cam.block<3, 3>(0, 0);
}

Timestamp Pipeline::td_ns() const { return static_cast<Timestamp>(std::llround(filter_.td() * 1e9)); }

// ---------------------------------------------------------------- input

void Pipeline::push_imu(const ImuSample& m) {
    ++in_.imu;
    if (!m.gyro.allFinite() || !m.accel.allFinite()) {
        ++in_.imu_nonfinite;
        return;
    }
    if (have_imu_ && m.t <= last_imu_t_) {
        ++(m.t == last_imu_t_ ? in_.imu_duplicate : in_.imu_disorder);
        return;
    }
    have_imu_ = true;
    last_imu_t_ = m.t;
    imu_.push_back(m);
    run();
}

void Pipeline::push_frame(InputFrame f) {
    ++in_.frames;
    for (const auto& o : f.frame.features)
        if (!o.uv.allFinite()) {
            ++in_.frame_nonfinite;
            return;
        }
    if (have_frame_ && f.frame.t <= newest_frame_t_) {
        ++(f.frame.t == newest_frame_t_ ? in_.frame_duplicate : in_.frame_disorder);
        return;
    }
    have_frame_ = true;
    newest_frame_t_ = f.frame.t;
    // Live: the filter may already be past this frame (the camera was stale and the IMU went on).
    if (filter_.initialized() && fed_ > 0 && imu_[fed_ - 1].t > f.frame.t + td_ns()) {
        ++in_.frames_late_dropped;
        return;
    }
    const auto arrival = f.arrival == std::chrono::steady_clock::time_point{} ? std::chrono::steady_clock::now() : f.arrival;
    frames_.push_back({std::move(f), arrival});
    while (max_pending_frames_ > 0 && frames_.size() > max_pending_frames_) {
        frames_.pop_front();
        ++in_.frames_overflow;
    }
    run();
}

void Pipeline::push_baro(Timestamp t, double alt) {
    ++in_.baro;
    if (!std::isfinite(alt) || (have_baro_ && t <= last_baro_t_)) {
        ++in_.baro_disorder;
        return;
    }
    have_baro_ = true;
    last_baro_t_ = t;
    baro_.emplace_back(t, alt);
    run();
}

void Pipeline::push_landed(Timestamp t, int state) {
    ++in_.landed;
    if (have_landed_ && t <= last_landed_t_) {
        ++in_.landed_disorder;
        return;
    }
    have_landed_ = true;
    last_landed_t_ = t;
    landed_.emplace_back(t, state);
    run();
}

void Pipeline::close_imu() { imu_closed_ = true, run(); }
void Pipeline::close_camera() { cam_closed_ = true, run(); }
void Pipeline::close_baro() { baro_closed_ = true, run(); }
void Pipeline::close_landed() { landed_closed_ = true, run(); }
void Pipeline::close_all() {
    imu_closed_ = cam_closed_ = baro_closed_ = landed_closed_ = true;
    run();
}

bool Pipeline::stream_ready(bool closed, bool any, Timestamp newest, Timestamp t) const {
    if (closed || (any && newest >= t)) return true;
    // Live: a stream that fell more than max_wait_s behind the IMU no longer holds the rest back.
    if (max_wait_s_ > 0 && have_imu_) {
        const Timestamp ref = any ? newest : (imu_.empty() ? last_imu_t_ : imu_.front().t);
        return to_sec(last_imu_t_ - ref) > max_wait_s_;
    }
    return false;
}

// ---------------------------------------------------------------- ordering

void Pipeline::run() {
    if (in_run_) return;  // output callbacks must not re-enter
    in_run_ = true;
    const auto half = static_cast<Timestamp>(cfg_.rate_window_s * 0.5e9);
    for (;;) {
        if (!frames_.empty()) {
            const Timestamp T = frames_.front().f.frame.t + td_ns();
            while (fed_ < imu_.size() && imu_[fed_].t <= T) feed_imu(imu_[fed_++]);
            const bool have_next = fed_ < imu_.size();
            if (!have_next && !imu_closed_) break;  // wait for the IMU to pass the frame
            const bool lookahead = imu_closed_ || (!imu_.empty() && imu_.back().t >= T + half);
            if (!lookahead) break;
            if (!stream_ready(baro_closed_, have_baro_, last_baro_t_, T) ||
                !stream_ready(landed_closed_, have_landed_, last_landed_t_, T))
                break;
            Pending p = std::move(frames_.front());
            frames_.pop_front();
            const ImuSample* next = have_next ? &imu_[fed_] : nullptr;
            const Timestamp tf = p.f.frame.t;
            if (tf < t_start_ || tf > t_end_ || !filter_.initialized()) {
                in_.frames_before_init += !filter_.initialized();
                continue;
            }
            // process_frame may not keep `next` past this call (imu_ is not changed meanwhile).
            process_frame(p, next);
            continue;
        }
        if (fed_ >= imu_.size()) break;
        // No frame waiting: the next IMU sample goes in only if no frame can come before it.
        const Timestamp t = imu_[fed_].t;
        if (!stream_ready(cam_closed_, have_frame_, newest_frame_t_ + td_ns(), t)) break;
        feed_imu(imu_[fed_++]);
    }
    trim();
    in_run_ = false;
}

void Pipeline::trim() {
    // IMU look-ups reach back to the previous frame / update frame; keep 2 s more than that.
    if (imu_.size() > 4000 && fed_ > 2000) {
        Timestamp keep = imu_[fed_ - 1].t - Timestamp{2'000'000'000};
        if (t_prev_imu_ >= 0) keep = std::min(keep, t_prev_imu_ - Timestamp{2'000'000'000});
        if (t_prev_update_ >= 0) keep = std::min(keep, t_prev_update_ - Timestamp{2'000'000'000});
        size_t n = 0;
        while (n + 1 < fed_ && imu_[n + 1].t < keep) ++n;
        if (n > 1000) {
            imu_.erase(imu_.begin(), imu_.begin() + static_cast<long>(n));
            fed_ -= n;
        }
    }
    if (baro_.size() > 2000) {
        const long used = n_baro_seen_ - baro_erased_;  // entries already passed
        if (used > 1000) {
            baro_.erase(baro_.begin(), baro_.begin() + (used - 1));
            baro_erased_ += used - 1;
        }
    }
    if (landed_.size() > 2000 && t_prev_update_ >= 0) {
        size_t n = 0;
        while (n + 1 < landed_.size() && landed_[n + 1].first < t_prev_update_ - Timestamp{10'000'000'000}) ++n;
        if (n > 1000) landed_.erase(landed_.begin(), landed_.begin() + static_cast<long>(n));
    }
}

void Pipeline::feed_imu(const ImuSample& m) {
    if (m.t < t_start_ || m.t > t_end_) return;
    if (!filter_.initialized() && cfg_.filter.init_mode == "ground_truth") {
        State gt;
        if (init_ref_ && init_ref_(m.t, gt)) {
            filter_.init_from_state(gt);
            stats_.t_init = m.t;
        }
    }
    filter_.add_imu(m);
    if (!filter_.initialized()) {
        // Static start; yaw and the origin from the reference (the compass on the drone).
        State gt;
        if (init_ref_ && init_ref_(m.t, gt) && filter_.try_init_static(gt.q.toRotationMatrix(), gt.p))
            stats_.t_init = m.t;
    }
}

// Horizontal acceleration change in the path frame over the excitation window (iteration guard):
// the largest range (max - min) of its along-track or cross-track part. Velocity and scale are
// observable from distant features only when the acceleration changes (turns in and out, speed
// changes); a constant acceleration (straight leg, constant turn) or a hover gives none.
bool Pipeline::excited() const {
    const auto window = static_cast<Timestamp>(cfg_.quality.excitation_window_s * 1e9);
    if (accel_path_.empty() || accel_since_ < 0 || accel_path_.back().first - accel_since_ < window) return false;
    Eigen::Vector2d lo = accel_path_.front().second, hi = lo;
    for (const auto& [t, a] : accel_path_) {
        lo = lo.cwiseMin(a);
        hi = hi.cwiseMax(a);
    }
    return (hi - lo).maxCoeff() >= cfg_.iteration_min_accel_change;
}

// ---------------------------------------------------------------- one frame

void Pipeline::process_frame(Pending& pend, const ImuSample* next) {
    const CameraFrame& frame = pend.f.frame;
    const Timestamp t_imu = frame.t + td_ns();
    stats_.n_late += filter_.state().t > t_imu;
    filter_.propagate_to(t_imu, next);
    FrameNumbers k;
    CameraFrame f = frame;
    const unsigned frame_faults = active_faults(faults_, frame.t, t_fault_ref_);
    const bool blackout = frame_faults & (1u << Fault::BLACKOUT);
    const bool frozen = frame_faults & (1u << Fault::FROZEN);
    if (!frozen) {
        frozen_held_ = false;
        frozen_image_.release();
    }
    // Frames with an image (or an image file) go through the tracker; feature frames do not.
    const bool run_tracker = !pend.f.image.empty() || !f.image_path.empty();
    if (!run_tracker) {
        if (frozen) {
            if (!frozen_held_) frozen_features_ = f.features;
            f.features = frozen_features_;
            frozen_held_ = true;
        }
        if (blackout) f.features.clear();
    }
    if (run_tracker) {
        const auto t0 = std::chrono::steady_clock::now();
        FrameInput in;
        in.t = f.t;
        in.image = !pend.f.image.empty() ? pend.f.image : cv::imread(f.image_path, cv::IMREAD_GRAYSCALE);
        // An image that cannot be read or has the wrong size or type is used as a black frame (no
        // features; the monitor sees it), never passed on: the tracker asserts on it.
        if (in.image.empty() || in.image.type() != CV_8UC1 || in.image.cols != sensors_.camera.width ||
            in.image.rows != sensors_.camera.height) {
            ++in_.frames_bad_image;
            in.image = cv::Mat::zeros(sensors_.camera.height, sensors_.camera.width, CV_8UC1);
        }
        if (frozen) {
            if (!frozen_held_) frozen_image_ = in.image.clone();
            in.image = frozen_image_.clone();
            frozen_held_ = true;
        }
        if (blackout) in.image.setTo(0);
        if (t_prev_imu_ >= 0)
            in.R_cprev_ccur = R_bc_.transpose() * integrate_gyro(imu_, t_prev_imu_, t_imu, filter_.state().bg) * R_bc_;
        in.have_attitude = true;
        in.R_world_cam = filter_.state().q.toRotationMatrix() * R_bc_;
        in.down_world = sensors_.gravity_world.normalized();
        tracker_->set_keep(msckf_->landmark_ids(filter_));
        const FrameStats fs = tracker_->process(in);
        frame_tracked_ratio_ = fs.attempted > 0 ? static_cast<double>(fs.tracked) / fs.attempted : -1;
        frame_brightness_ = fs.image.brightness;
        frame_blur_ = fs.image.blur;
        f.features = tracker_->features();
        k.ms_track = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        stats_.ms_track_sum += k.ms_track;
        ++stats_.n_tracked;
    }
    apply_outliers(faults_, frame.t, t_fault_ref_, f.features, outlier_rng_);
    t_prev_imu_ = t_imu;
    // The visual update runs on every update_stride-th frame only (the tracker on all of them).
    if (frame_index_++ % cfg_.update_stride != 0) return;
    const double motion = median_feature_motion(prev_frame_, f);  // -1: no features in common
    int common = 0;
    {
        std::set<int64_t> before;
        for (const auto& o : prev_frame_.features) before.insert(o.id);
        for (const auto& o : f.features) common += static_cast<int>(before.count(o.id));
    }
    prev_frame_ = f;
    // FC landed flag: the newest message at or before this time says "on the ground" and is at
    // most max_flag_age_s old (Filter::zero_velocity_update also needs the image and accelerometer).
    bool landed = false;
    const auto msg = std::upper_bound(landed_.begin(), landed_.end(), t_imu,
                                      [](Timestamp t, const auto& m) { return t < m.first; });
    if (msg != landed_.begin()) {
        const auto& m = *std::prev(msg);
        landed = m.second == 1 && to_sec(t_imu - m.first) <= cfg_.max_flag_age_s;
    }
    k.zupt = filter_.zero_velocity_update(motion >= 0 && motion < cfg_.image_still_px,
                                          motion >= cfg_.image_still_px, landed);
    // Baro: the newest sample at or before this time, each sample used once.
    const auto b = std::upper_bound(baro_.begin(), baro_.end(), t_imu,
                                    [](Timestamp t, const auto& m) { return t < m.first; });
    const long b_abs = (b - baro_.begin()) + baro_erased_;
    if (b != baro_.begin() && b_abs > n_baro_seen_) {
        n_baro_seen_ = b_abs;
        stats_.n_baro += filter_.baro_update(std::prev(b)->second);
    }
    // Body rate at the frame time for the td Jacobian and the rolling-shutter correction: the mean
    // over a window centred on it (the ordering rule made sure the IMU reaches its end).
    const auto half = static_cast<Timestamp>(cfg_.rate_window_s * 0.5e9);
    const Eigen::Vector3d gyro = average_gyro(imu_, t_imu - half, t_imu + half);
    // Iteration guard (off: the configured iterations on every frame).
    k.iterations = cfg_.msckf.iterations;
    if (cfg_.msckf.iterations > 1 && cfg_.iteration_guard == IterationGuard::EXCITATION && !excited())
        k.iterations = 1;
    msckf_->set_iterations(k.iterations);
    stats_.n_iterated += k.iterations > 1;
    const auto t_visual = std::chrono::steady_clock::now();
    const bool frozen_frame = cfg_.skip_frozen_frames && k.zupt == 0 && motion >= 0 &&
                              motion <= cfg_.quality.frozen_motion_max_px && common >= cfg_.quality.frozen_min_features;
    MsckfStats ms;
    if (frozen_frame) {
        ms.landmarks = static_cast<int>(filter_.landmarks().size());
        ++stats_.n_frozen_skipped;
    } else {
        ms = msckf_->process(filter_, f, k.zupt != 0, gyro);
    }
    stats_.ms_visual_sum += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_visual).count();
    stats_.n_shifts += filter_.shift_origin_if_far();
    k.n_msckf = ms.used;
    k.n_rejected = ms.rejected;
    k.n_landmarks = ms.landmarks;
    k.n_landmark_rejected = ms.landmark_rejected;
    k.n_no_geometry = ms.no_geometry;
    k.update_rejected = ms.update_rejected;
    k.ms_propagate = filter_.take_ms_propagate();
    k.ms_update = filter_.take_ms_update();
    stats_.n_static += k.zupt != 0;
    stats_.n_used += ms.used;
    stats_.n_rejected += ms.rejected;
    stats_.n_no_geometry += ms.no_geometry;
    stats_.ms_sum += k.ms_propagate + k.ms_update;

    OutputRecord rec;
    rec.t_frame = frame.t;
    rec.td_sigma = std::sqrt(filter_.covariance()(Filter::TD, Filter::TD));
    rec.C = filter_.ordinary_covariance();
    rec.C_bg = filter_.covariance().block<3, 3>(Filter::BG, Filter::BG);
    rec.state = filter_.world_state();
    rec.td = filter_.td();
    rec.baro_bias = filter_.baro_bias();
    rec.gyro = gyro;
    rec.k = k;
    rec.faults = frame_faults;
    rec.quality_on = cfg_.quality_on;
    // Without the monitor: quality 0 (unknown), position and velocity sent as valid.
    rec.decision.position_valid = rec.decision.velocity_valid = true;
    rec.decision.quality = 0;
    // Iteration guard signal: horizontal acceleration in the path frame since the last update frame.
    if (t_prev_update_ >= 0) {
        const ImuWindow iw = summarize_imu(imu_, t_prev_update_, t_imu);
        const State& s = filter_.state();
        const Eigen::Vector3d down = sensors_.gravity_world.normalized();
        const Eigen::Vector3d vh = s.v - s.v.dot(down) * down;
        if (iw.n > 0 && vh.norm() >= cfg_.quality.excitation_min_speed) {
            const Eigen::Vector3d a = s.q * (iw.mean_accel - s.ba) + sensors_.gravity_world;
            const Eigen::Vector3d along = vh.normalized(), cross = down.cross(along);
            if (accel_since_ < 0) accel_since_ = t_imu;
            accel_path_.emplace_back(t_imu, Eigen::Vector2d(a.dot(along), a.dot(cross)));
            const auto window = static_cast<Timestamp>(cfg_.quality.excitation_window_s * 1e9);
            while (accel_path_.front().first < t_imu - window) accel_path_.pop_front();
        } else {
            accel_path_.clear();
            accel_since_ = -1;
        }
    }
    if (cfg_.quality_on) {
        QualityNumbers& qn = rec.qn;
        const ImuWindow iw = t_prev_update_ >= 0 ? summarize_imu(imu_, t_prev_update_, t_imu) : ImuWindow{};
        const State& s = filter_.state();
        FrameSignals sig;
        sig.t = t_imu;
        sig.features = qn.features = static_cast<int>(f.features.size());
        sig.cells = qn.cells = occupied_cells(f.features, sensors_.camera.width, sensors_.camera.height,
                                              cfg_.quality.grid_cols, cfg_.quality.grid_rows);
        sig.tracked_ratio = run_tracker ? frame_tracked_ratio_ : -1;
        sig.msckf_used = ms.used;
        sig.msckf_rejected = ms.rejected;
        sig.joint_rejected = ms.update_rejected;
        sig.imu_rate_hz = iw.rate_hz;
        sig.imu_gap_ms = iw.max_gap_ms;
        sig.td_change_ms = t_prev_update_ >= 0 ? (filter_.td() - td_prev_update_) * 1e3 : 0;
        sig.speed = s.v.norm();
        sig.C_vel = rec.C.block<3, 3>(6, 6);
        sig.image_motion_px = motion;
        sig.common_features = common;
        sig.landmark_used = ms.landmark_used;
        sig.landmarks = static_cast<int>(filter_.landmarks().size());
        sig.still = k.zupt != 0;
        for (const auto& l : filter_.landmarks())
            sig.oldest_landmark_age_s = std::max(sig.oldest_landmark_age_s, to_sec(f.t - l.born));
        qn.q = monitor_.update(sig);
        qn.out = decide_output(qn.q, monitor_, rec.C.block<3, 3>(0, 0), cfg_.quality);
        qn.poserr = poserr_463(rec.C.block<3, 3>(0, 0));
        // E1: mean specific force since the last update frame, rotated with the attitude now.
        const Eigen::Vector3d a_world = iw.n > 0 ? Eigen::Vector3d(s.q * (iw.mean_accel - s.ba) + sensors_.gravity_world)
                                                 : Eigen::Vector3d::Constant(NAN);
        qn.e1 = excitation_.add(t_imu, a_world, s.v, sensors_.gravity_world.normalized());
        if (run_tracker) {
            qn.brightness = frame_brightness_;
            qn.blur = frame_blur_;
        }
        rec.decision = qn.out;
        // Recovery: the images disagree with the state and nothing is accepted any more. Done
        // after this record; the monitor stays LOST until good frames come back.
        if (!(qn.q.fails & FAIL_VISUAL_REJECTED)) t_lockout_ = -1;
        else if (t_lockout_ < 0) t_lockout_ = t_imu;
        if (cfg_.recovery.enabled && t_lockout_ >= 0 && to_sec(t_imu - t_lockout_) >= cfg_.recovery.after_lockout_s &&
            (t_last_recovery_ < 0 || to_sec(t_imu - t_last_recovery_) >= cfg_.recovery.cooldown_s) &&
            filter_.restart_uncertain(cfg_.recovery.sigma_vel, cfg_.recovery.sigma_bg, cfg_.recovery.sigma_ba,
                                      cfg_.recovery.sigma_td, cfg_.recovery.sigma_att)) {
            t_last_recovery_ = t_imu;
            ++stats_.n_recoveries;
            rec.restarted = true;
            monitor_.note_restart();
        }
        ++stats_.n_state[static_cast<int>(qn.q.state)];
        stats_.n_e1 += qn.e1.flag;
        stats_.n_e1_window += std::isfinite(qn.e1.range);
        td_prev_update_ = filter_.td();
    }
    t_prev_update_ = t_imu;
    rec.latency_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - pend.arrival).count();
    ++stats_.n_out;
    stats_.latency_ms.push_back(static_cast<float>(rec.latency_ms));
    if (output_) output_(rec);
}

}  // namespace vio
