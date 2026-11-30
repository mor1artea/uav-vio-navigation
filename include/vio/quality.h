// Quality monitor: GOOD / DEGRADED / LOST, a score, and what would be sent (DESIGN.md section 7 and
// section 11, "Step 4 plan"). Passive: it reads what the tracker, the MSCKF and the filter already
// produce and never changes the filter.
//
// Per update frame:
//   - frame checks (each a pass or a named fail, limits from quality: in config/vio.yaml):
//     features in the frame, occupied grid cells, the tracker's forward-backward pass rate (only
//     when the tracker runs), share of MSCKF tracks rejected by chi2 (only with enough tracks),
//     the joint gate, IMU rate and largest IMU gap since the last update frame, td change since the
//     last update frame, speed, frozen image (the features did not move at all since the last update
//     frame: a repeated camera buffer; a real image always has some sub-pixel noise), and visual
//     lock-out (no MSCKF track and no landmark accepted for visual_rejected_s while at least
//     visual_rejected_min tracks were tested and rejected: the image and the filter disagree, and an
//     EKF whose state drifted away from the images never accepts them again; HANDOFF.md section 2
//     item 2, the "report LOST" baseline D3). A frame is good when every check passes.
//   - velocity sigma: the square root of the largest eigenvalue of the velocity covariance (vz
//     included), so the worst direction counts.
//   - state: DEGRADED when the frame is not good or the velocity sigma is above vel_sigma_degraded
//     (where the velocity is sent as NaN); LOST when there was no good frame for lost_after_bad_s,
//     or the velocity sigma is above vel_sigma_lost. Back to GOOD only after good_frames_to_recover
//     good frames in a row, each with the velocity sigma at or below vel_sigma_degraded. LOST is
//     left only through RECOVERING (below; with recovering_min_s <= 0 directly to GOOD, or to
//     DEGRADED while a cap holds, as before). The monitor starts in DEGRADED.
//   - RECOVERING (docs/FULL_IMPLEMENTATION_AND_FIX_REPORT.md, task 3): after LOST the K good frames
//     only show that the images are usable again, not that the state is right. The fault replays
//     found GOOD 0.2 s after LOST with velocity errors of 1 to 3 m/s at a sigma below 0.9 m/s. In
//     RECOVERING nothing is sent (score -1, position and velocity NaN, as in LOST). It ends in LOST
//     at the first frame that is not good (or a velocity sigma above vel_sigma_degraded, or the LOST
//     conditions), and in GOOD (DEGRADED while a cap holds) when all of these hold: recovering_min_s
//     in RECOVERING (recovering_after_restart_s when a recovery restart, note_restart(), was made
//     since the last valid output), at least recovering_min_visual_frames frames with an accepted
//     visual update (or a zero-velocity update: standing still, the velocity is measured directly), and the velocity sigma not above recovering_sigma_growth_max times its lowest
//     value in RECOVERING (the updates bring it down; a sigma that grows is not converging).
//   - the position sigma does not change the state or the score (your decision, 2026-11-26).
//   - two conditions cap the state at DEGRADED (QualityResult::caps; the FC still fuses DEGRADED).
//     They are not failed frames: they do not count for LOST, and LOST is entered and left as
//     before (after good_frames_to_recover good frames LOST goes to GOOD, or to DEGRADED while a
//     condition holds). GOOD comes back after good_frames_to_recover frames in a row without them.
//     Few tracks: no landmark in the state and fewer than few_tracks_min MSCKF tracks used in all
//     the updates of the last few_tracks_window_s (off while the filter is still, and until that
//     much time of updates has been collected). Old landmarks: the oldest landmark in the state is
//     older than old_landmark_age_s; once those landmarks are gone the flag clears, although the
//     drift they let in stays in the position (DESIGN.md section 11, long hover).
//     Velocity not observed (CAP_VEL_UNOBSERVED, docs/FULL_VIO_CODE_AUDIT_AND_FIX_REPORT.md): the
//     velocity variance in its worst direction (sigma_v^2) grew over the last vel_obs_window_s at
//     more than vel_obs_growth_min times accel_noise_density^2 (the rate at which the accelerometer
//     noise alone makes it grow). A velocity the updates measure keeps a bounded variance; one they
//     do not measure grows like dead reckoning. That is what happens on straight legs and constant
//     turns (no change of acceleration, so no scale): there the error grows far faster than the
//     covariance says (synthetic 5 km leg: 6 m/s error at sigma 0.7 m/s), so the growth of the
//     covariance is the signal, not its size. Not a failed frame: it caps the state at DEGRADED.
//
// Score (DESIGN.md section 11): with m_v = clamp(1 - sigma_v / vel_sigma_degraded) and
// m_l = clamp(1 - sigma_v / vel_sigma_lost), c = share of the applicable checks that pass, f = the
// floor (output.viso_qual_min, the FC's VISO_QUAL_MIN):
//   GOOD 50 + 50 m_v (50-100), DEGRADED f + (49 - f) c m_l (f-49), LOST -1.
// So only LOST stops the FC from fusing (your decision, 2026-11-27).
//
// Low excitation (E1 of the step 4 plan): logged only, changes neither state, score nor output. The
// acceleration across the direction of flight (horizontal, gravity removed) at each update frame;
// the flag is set when it varied by less than min_range over the last window_s of flight above
// min_speed. On synthetic data the speed comes out biased on straight legs and constant circles,
// where this acceleration hardly changes; turns in and out are what makes the speed observable.
#pragma once

#include "vio/types.h"

#include <Eigen/Core>

#include <deque>
#include <limits>
#include <string>
#include <vector>

namespace vio {

struct QualityConfig {
    double lost_after_bad_s = 2.0;
    int min_features = 30;           // quality.min_tracks
    int min_grid_cells = 12;
    double min_tracked_ratio = 0.5;  // tracker forward-backward pass rate
    double min_inlier_ratio = 0.6;   // MSCKF: used / (used + chi2 rejected)
    int min_tracks_for_ratio = 10;   // fewer tracks in the update: the ratio is not checked
    double imu_rate_min_hz = 150;
    double imu_gap_max_ms = 20;
    double td_change_max_ms = 10;
    double max_speed = 25;
    double frozen_motion_max_px = 1e-3;  // median feature motion at or below this: frozen image
    int frozen_min_features = 10;        // features in common needed to judge it
    double visual_rejected_s = 1.0;      // visual lock-out, see above; <= 0: off
    int visual_rejected_min = 10;
    double vel_sigma_degraded = 0.9;  // output.velocity_nan_sigma_factor * output.viso_vel_m_nse
    double vel_sigma_lost = 2.0;
    int good_frames_to_recover = 5;
    double recovering_min_s = 2.0;           // RECOVERING, see above; <= 0: off (LOST -> GOOD as before)
    double recovering_after_restart_s = 4.0;
    int recovering_min_visual_frames = 10;
    double recovering_sigma_growth_max = 1.1;
    double few_tracks_window_s = 1.0;  // caps, see above
    int few_tracks_min = 3;
    double old_landmark_age_s = 60.0;
    double vel_obs_window_s = 60.0;   // CAP_VEL_UNOBSERVED, see above; window <= 0: off
    double vel_obs_growth_min = 0.2;
    double accel_noise_density = 0.04;  // m/s^2/sqrt(Hz), the filter's (set from the IMU config)
    int score_floor = 10;              // output.viso_qual_min: lowest DEGRADED score
    int grid_cols = 8, grid_rows = 6;  // tracker.grid, for counting occupied cells
    // E1, low excitation (log only)
    double excitation_window_s = 10;
    double excitation_min_range = 1.0;  // m/s^2
    double excitation_min_speed = 3.0;  // m/s
};

// Everything the checks need for one update frame. Negative values mean "not known" for
// tracked_ratio, imu_rate_hz and imu_gap_ms (that check is then not applied).
struct FrameSignals {
    Timestamp t = 0;
    int features = 0;
    int cells = 0;
    double tracked_ratio = -1;
    int msckf_used = 0, msckf_rejected = 0;
    bool joint_rejected = false;
    double imu_rate_hz = -1, imu_gap_ms = -1;
    double td_change_ms = 0;
    double speed = 0;
    // Median feature motion since the last update frame and the number of features in common
    // (motion < 0: not known, the frozen check is then not applied).
    double image_motion_px = -1;
    int common_features = 0;
    int landmark_used = 0;              // landmark observations accepted in this update
    Eigen::Matrix3d C_vel = Eigen::Matrix3d::Zero();
    int landmarks = 0;                  // in the state after this update
    bool still = false;                 // zero-velocity update this frame (the drone stands)
    double oldest_landmark_age_s = -1;  // -1: no landmark
};

enum class QualityState { GOOD = 0, DEGRADED = 1, LOST = 2, RECOVERING = 3 };

// Bits of QualityResult::fails, one per frame check.
enum QualityFail : unsigned {
    FAIL_FEATURES = 1, FAIL_CELLS = 2, FAIL_TRACKED = 4, FAIL_INLIERS = 8, FAIL_JOINT_GATE = 16,
    FAIL_IMU_RATE = 32, FAIL_IMU_GAP = 64, FAIL_TD_CHANGE = 128, FAIL_SPEED = 256,
    FAIL_FROZEN = 512, FAIL_VISUAL_REJECTED = 1024,
};

// Bits of QualityResult::caps: conditions that hold the state at DEGRADED.
enum QualityCap : unsigned { CAP_FEW_TRACKS = 1, CAP_OLD_LANDMARKS = 2, CAP_VEL_UNOBSERVED = 4 };

struct QualityResult {
    QualityState state = QualityState::DEGRADED;
    int score = 1;
    unsigned fails = 0;     // QualityFail bits of this frame
    unsigned caps = 0;      // QualityCap bits of this frame
    double sigma_v = 0;     // m/s
    // Growth rate of sigma_v^2 over the last vel_obs_window_s, in units of accel_noise_density^2
    // (CAP_VEL_UNOBSERVED). NaN until the window is full.
    double vel_var_growth = std::numeric_limits<double>::quiet_NaN();
};

class QualityMonitor {
public:
    explicit QualityMonitor(const QualityConfig& cfg) : cfg_(cfg) {}
    QualityResult update(const FrameSignals& s);
    // A recovery restart (Filter::restart_uncertain) was made after this update: LOST, and the next
    // RECOVERING lasts at least recovering_after_restart_s.
    void note_restart() {
        force_lost();
        restarted_ = true;
    }
    // The output found the covariance unusable: LOST from here on, left only through RECOVERING.
    void force_lost() {
        state_ = QualityState::LOST;
        good_in_row_ = clean_in_row_ = 0;
    }
    QualityState state() const { return state_; }

private:
    // CAP_VEL_UNOBSERVED (see above); growth: QualityResult::vel_var_growth.
    bool velocity_unobserved(Timestamp t, double sigma_v, bool still, double& growth);

    QualityConfig cfg_;
    QualityState state_ = QualityState::DEGRADED;
    bool started_ = false;
    Timestamp last_good_ = 0;
    int good_in_row_ = 0;   // good frames in a row (velocity sigma included)
    int clean_in_row_ = 0;  // the same, and no cap
    std::deque<std::pair<Timestamp, int>> used_;  // MSCKF tracks used per update, last window
    Timestamp window_start_ = -1;                 // first update after the last still period
    Timestamp reject_since_ = -1;  // first frame with a rejection since the last accepted visual update
    int rejected_run_ = 0;         // tracks rejected since then
    std::deque<std::pair<Timestamp, double>> var_v_;  // sigma_v^2 per update frame, last window
    Timestamp var_since_ = -1;  // start of the current run (a still period or a NaN restarts it)
    Timestamp rec_since_ = -1;  // RECOVERING since
    int rec_visual_ = 0;        // frames with an accepted visual update in RECOVERING
    double rec_sigma_min_ = 0;  // lowest velocity sigma in RECOVERING
    bool restarted_ = false;    // a recovery restart since the last valid output
};

// What would be sent for this frame (no MAVLink here). The covariance is the filter's, unchanged.
struct OutputDecision {
    bool position_valid = false;  // false: position NaN (LOST)
    bool velocity_valid = false;  // false: velocity NaN
    int quality = -1;
};

// Position: valid unless LOST or RECOVERING, and only with a finite, positive definite position covariance
// (never a NaN covariance with a valid position). Velocity: valid with the position and the
// velocity sigma at or below vel_sigma_degraded. If the covariance is unusable the monitor is
// forced to LOST and the result says so.
OutputDecision decide_output(QualityResult& q, QualityMonitor& monitor, const Eigen::Matrix3d& C_pos,
                             const QualityConfig& cfg);

// posErr as ArduPilot 4.6.3 computes it from our position variances, before its clamps (floor
// VISO_POS_M_NSE, EKF cap 10 m): cbrt(c0^2 + c6^2 + c11^2). For the log only.
double poserr_463(const Eigen::Matrix3d& C_pos);

// Square root of the largest eigenvalue of a 3x3 covariance.
double largest_sigma(const Eigen::Matrix3d& C);

// Grid cells (cols x rows over the image) with at least one feature.
int occupied_cells(const std::vector<FeatureObs>& features, int width, int height, int cols, int rows);

// IMU samples in (t0, t1]: count, rate, the largest gap (including the one from the last sample at
// or before t0), and the mean specific force.
struct ImuWindow {
    int n = 0;
    double rate_hz = -1, max_gap_ms = -1;
    Eigen::Vector3d mean_accel = Eigen::Vector3d::Zero();
};
ImuWindow summarize_imu(const std::vector<ImuSample>& imu, Timestamp t0, Timestamp t1);

// E1, low excitation. add(): t, the acceleration in the world frame (gravity removed), the velocity,
// and the unit vector pointing down. Log only.
class ExcitationMonitor {
public:
    explicit ExcitationMonitor(const QualityConfig& cfg) : cfg_(cfg) {}
    struct Result {
        bool flag = false;
        double a_lat = 0;   // m/s^2, NaN below min speed
        double range = 0;   // max - min of a_lat over the window, NaN until the window is full
    };
    Result add(Timestamp t, const Eigen::Vector3d& a_world, const Eigen::Vector3d& v_world,
               const Eigen::Vector3d& down);

private:
    QualityConfig cfg_;
    std::deque<std::pair<Timestamp, double>> buf_;
    Timestamp since_ = -1;  // start of the current stretch above min speed
};

}  // namespace vio
