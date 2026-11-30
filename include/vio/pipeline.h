// The VIO pipeline as one object, fed with measurements as they arrive (push_*), shared by the
// offline replay (vio_replay) and the live application (vio_live):
//
//   IMU, camera, baro, landed flag  -> input checks (time order, finite values)
//   -> synchronization (frames at their time in the IMU clock, frame time + td)
//   -> tracker (on images) -> zero-velocity / baro / MSCKF updates -> quality monitor
//   -> recovery (optional) -> one OutputRecord per update frame (callback).
//
// Processing order. The result depends only on the measurements, not on when they arrive: a frame
// at IMU time T = t_frame + td is processed after every IMU sample at or before T was given to the
// filter and before any later one, with the first later sample as "next" (exactly what
// replay_in_imu_time does for a whole session). An IMU sample is given to the filter only when no
// frame can still come before it: the newest frame received is at or after it (camera time + td),
// or the camera stream is closed, or (live only) the camera is stale. A frame waits until the IMU
// reaches T + rate_window/2 (the body rate around the frame is averaged over that window) and until
// the baro and landed streams, if present, have reached T. So replaying a session through push_*
// in any interleaving gives the same output as vio_replay (tests/test_pipeline.cpp checks it).
//
// Live: streams can stall. With max_wait_s > 0, a stream whose newest sample is more than
// max_wait_s behind the newest IMU sample no longer holds the others back. A frame that then comes
// in after the filter has passed its time is dropped and counted (frames_late_dropped), never
// processed out of order. max_wait_s <= 0 (replay): always wait, deterministic.
//
// Input checks (each counted in InputStats, never silently): IMU samples and frames whose time is
// not after the previous one of the same stream (duplicates, reordering) and samples with
// non-finite values are dropped.
#pragma once

#include "vio/camera_model.h"
#include "vio/filter.h"
#include "vio/frontend.h"
#include "vio/inject.h"
#include "vio/msckf.h"
#include "vio/quality.h"
#include "vio/types.h"

#include <yaml-cpp/yaml.h>

#include <chrono>
#include <deque>
#include <functional>
#include <memory>
#include <opencv2/core.hpp>
#include <random>
#include <string>
#include <vector>

namespace vio {

struct RecoveryConfig {
    bool enabled = false;  // filter.recovery (Filter::restart_uncertain), off by default
    double sigma_vel = 3.0, sigma_bg = 0.01, sigma_ba = 0.2, sigma_td = 0.01;
    double sigma_att = 2.0 * M_PI / 180;
    double cooldown_s = 5.0, after_lockout_s = 3.0;
};

// Iterated update guard (filter.iterated_update.guard): which frames may iterate.
enum class IterationGuard { NONE, EXCITATION };

struct PipelineConfig {
    FilterConfig filter;
    MsckfConfig msckf;
    TrackerConfig tracker;
    QualityConfig quality;
    bool quality_on = true;
    double image_still_px = 1.0;
    double max_flag_age_s = 0.1;
    int update_stride = 1;
    double rate_window_s = 0.03;
    RecoveryConfig recovery;
    IterationGuard iteration_guard = IterationGuard::NONE;
    double iteration_min_accel_change = 0.5;  // m/s^2, see Pipeline::excited()
    // A frozen frame (the features did not move at all since the last update frame: a repeated camera
    // buffer, quality.frozen_motion_max_px with at least quality.frozen_min_features in common) is not
    // given to the MSCKF while the IMU says the drone moves: its zero-motion tracks are consistent with
    // "no rotation, no translation" and, accepted a few at a time, pulled the gyro bias and the
    // attitude off (fault replays: 5 deg attitude error, 18 m/s velocity error after 10 s frozen).
    // filter.frozen_frames: skip (default) or fuse (the earlier behaviour).
    bool skip_frozen_frames = true;
};

// Everything except the IMU noise source comes from the YAML (keys as in config/vio.yaml).
PipelineConfig pipeline_config(const YAML::Node& cfg, const ImuNoise& session_noise);

// Fixed description of the sensors.
struct SensorSetup {
    CameraInfo camera;
    Eigen::Vector3d gravity_world = Eigen::Vector3d(0, 0, 9.81);
};

// Start reference: attitude (yaw from the compass on the drone, ground truth in replays) and
// position at time t. Returns false if there is none for t. With init_mode ground_truth the whole
// state comes from here.
using InitReference = std::function<bool(Timestamp t, State& out)>;

// Camera frame as it arrives: feature tracks, or an image (image, or image_path to load).
struct InputFrame {
    CameraFrame frame;
    cv::Mat image;
    // When the frame arrived (for the latency); default: when push_frame is called.
    std::chrono::steady_clock::time_point arrival{};
};

struct FrameNumbers {
    int zupt = 0;  // zero-velocity update: 0 none, 1 still, 2 landed (Filter::zero_velocity_update)
    bool update_rejected = false;
    int n_msckf = 0, n_landmarks = 0, n_rejected = 0, n_no_geometry = 0, n_landmark_rejected = 0;
    double ms_track = 0, ms_propagate = 0, ms_update = 0;
    int iterations = 1;  // MSCKF iterations allowed on this frame (guard)
};

struct QualityNumbers {
    QualityResult q;
    OutputDecision out;
    int features = 0, cells = 0;
    double poserr = 0;
    ExcitationMonitor::Result e1;
    double brightness = NAN, blur = NAN;
};

// One per update frame: the estimate after this frame's updates and everything logged about it.
struct OutputRecord {
    Timestamp t_frame = 0;  // camera time stamp of the frame
    State state;            // world frame, at the frame's IMU time (state.t)
    double td = 0, td_sigma = 0, baro_bias = 0;
    Eigen::Matrix<double, 9, 9> C = Eigen::Matrix<double, 9, 9>::Zero();  // [p, theta, v], ordinary
    Eigen::Matrix3d C_bg = Eigen::Matrix3d::Zero();
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();  // mean raw gyro around the frame
    FrameNumbers k;
    bool quality_on = false;
    QualityNumbers qn;
    OutputDecision decision;  // what may be sent (without the monitor: valid, quality 0)
    unsigned faults = 0;      // injected faults active at this frame
    bool restarted = false;   // a recovery restart was made after this record
    double latency_ms = -1;   // arrival of the frame to this record (wall clock), -1 if unknown
};

struct InputStats {
    size_t imu = 0, frames = 0, baro = 0, landed = 0;
    size_t imu_duplicate = 0, imu_disorder = 0, imu_nonfinite = 0;
    size_t frame_duplicate = 0, frame_disorder = 0, frame_nonfinite = 0;
    size_t frames_late_dropped = 0;  // came in after the filter had passed their time (live)
    size_t frames_before_init = 0;   // before the filter started
    size_t frames_overflow = 0;      // dropped because too many waited for the IMU (live)
    size_t frames_bad_image = 0;     // image unreadable or of the wrong size: used as a black frame
    size_t baro_disorder = 0, landed_disorder = 0;
};

struct PipelineStats {
    size_t n_out = 0, n_static = 0, n_used = 0, n_rejected = 0, n_no_geometry = 0;
    double ms_sum = 0, ms_visual_sum = 0, ms_track_sum = 0;
    size_t n_tracked = 0;
    size_t n_state[4] = {0, 0, 0, 0};
    size_t n_e1 = 0, n_e1_window = 0;
    size_t n_shifts = 0, n_late = 0, n_recoveries = 0, n_baro = 0, n_iterated = 0, n_frozen_skipped = 0;
    Timestamp t_init = -1;
    std::vector<float> latency_ms;  // per output: frame arrival to output (wall clock)
};

class Pipeline {
public:
    Pipeline(const PipelineConfig& cfg, const SensorSetup& sensors, InitReference init_ref);

    // Measurements in arrival order (any interleaving of the streams). Checked, buffered, and
    // processed as far as the ordering rule allows; outputs go to the callback.
    void push_imu(const ImuSample& m);
    void push_frame(InputFrame f);
    void push_baro(Timestamp t, double altitude_m);
    void push_landed(Timestamp t, int landed_state);
    // The stream ends (or the session has none of it): nothing waits for it any more.
    void close_imu();
    void close_camera();
    void close_baro();
    void close_landed();
    void close_all();

    void set_output(std::function<void(const OutputRecord&)> cb) { output_ = std::move(cb); }
    void set_max_wait(double s) { max_wait_s_ = s; }
    // Live: at most this many frames wait for the IMU; beyond it the oldest is dropped and counted
    // (an IMU that stopped must not make the frames pile up). 0: no limit (replay).
    void set_max_pending_frames(size_t n) { max_pending_frames_ = n; }
    // Only measurements inside [t_start, t_end] reach the filter (replay --start / --duration);
    // the IMU outside still serves the look-ups (gyro around a frame).
    void set_window(Timestamp t_start, Timestamp t_end) { t_start_ = t_start, t_end_ = t_end; }
    // Fault injection on frames (blackout, frozen, outliers; vio/inject.h), timed from t_ref.
    void set_faults(std::vector<Fault> faults, Timestamp t_ref) { faults_ = std::move(faults), t_fault_ref_ = t_ref; }

    const Filter& filter() const { return filter_; }
    const PipelineStats& stats() const { return stats_; }
    const InputStats& input_stats() const { return in_; }
    bool initialized() const { return filter_.initialized(); }
    size_t pending_imu() const { return imu_.size() - fed_; }
    size_t pending_frames() const { return frames_.size(); }

private:
    struct Pending {
        InputFrame f;
        std::chrono::steady_clock::time_point arrival;
    };
    void run();
    void feed_imu(const ImuSample& m);
    void process_frame(Pending& p, const ImuSample* next);
    bool stream_ready(bool closed, bool any, Timestamp newest, Timestamp t) const;
    void trim();
    Timestamp td_ns() const;
    bool excited() const;  // iteration guard

    PipelineConfig cfg_;
    SensorSetup sensors_;
    InitReference init_ref_;
    std::function<void(const OutputRecord&)> output_;
    double max_wait_s_ = 0;
    size_t max_pending_frames_ = 0;
    Timestamp t_start_ = std::numeric_limits<Timestamp>::min(), t_end_ = std::numeric_limits<Timestamp>::max();

    std::unique_ptr<Camera> camera_;
    Filter filter_;
    std::unique_ptr<Msckf> msckf_;
    std::unique_ptr<Tracker> tracker_;
    QualityMonitor monitor_;
    ExcitationMonitor excitation_;
    Eigen::Matrix3d R_bc_;

    // Buffers. imu_ holds what was received (look-ups), fed_ how many of them the filter has had.
    std::vector<ImuSample> imu_;
    size_t fed_ = 0;
    std::deque<Pending> frames_;
    std::vector<std::pair<Timestamp, double>> baro_;
    long baro_erased_ = 0;  // entries removed from the front of baro_ (absolute indices)
    std::vector<std::pair<Timestamp, int>> landed_;
    bool imu_closed_ = false, cam_closed_ = false, baro_closed_ = false, landed_closed_ = false;
    bool have_frame_ = false;
    Timestamp newest_frame_t_ = 0;  // camera clock
    Timestamp last_imu_t_ = 0, last_baro_t_ = 0, last_landed_t_ = 0;
    bool have_imu_ = false, have_baro_ = false, have_landed_ = false;
    bool in_run_ = false;

    // Per-frame state (as in the replay loop before).
    Timestamp t_prev_imu_ = -1, t_prev_update_ = -1;
    int frame_index_ = 0;
    double td_prev_update_ = 0;
    CameraFrame prev_frame_;
    long n_baro_seen_ = 0;
    double frame_tracked_ratio_ = -1, frame_brightness_ = NAN, frame_blur_ = NAN;
    std::vector<Fault> faults_;
    Timestamp t_fault_ref_ = 0;
    cv::Mat frozen_image_;
    std::vector<FeatureObs> frozen_features_;
    bool frozen_held_ = false;
    std::mt19937 outlier_rng_{12345};
    Timestamp t_last_recovery_ = -1, t_lockout_ = -1;
    // Iteration guard: horizontal acceleration in the path frame per update frame.
    std::deque<std::pair<Timestamp, Eigen::Vector2d>> accel_path_;
    Timestamp accel_since_ = -1;

    PipelineStats stats_;
    InputStats in_;
};

}  // namespace vio
