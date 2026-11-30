// vio_replay: replays a session (synthetic or EuRoC) in time order and writes a trajectory.
//
//   --mode gt   writes the ground truth at the camera times (checks the replay and metrics chain)
//   --mode imu  pure IMU integration from the ground-truth start state (dead reckoning)
//   --mode vio  the filter (settings from --config, see config/replay_*.yaml for datasets). Feature
//               tracks come from the session (synthetic), from --features (vio_track output), or
//               from the tracker run here on the session's images. Only the last one is the full
//               system: the filter gives the tracker its attitude (sky mask), gyro bias and the
//               landmarks it must keep.
//
// Output: CSV, one row per camera frame. The first 8 columns are always
// "timestamp [ns],p_x,p_y,p_z,q_w,q_x,q_y,q_z", so tools/metrics.py reads every mode. The vio mode
// adds velocity, biases, td, baro bias, the pose covariance (upper triangle of the 6x6 block in
// the order p_x p_y p_z th_x th_y th_z, attitude error in the world frame), the velocity
// covariance, and per-frame numbers; the header names every column. With quality.enabled the
// quality monitor (vio/quality.h) adds its columns at the end; the columns before them do not change:
//   q_state 0 GOOD / 1 DEGRADED / 2 LOST / 3 RECOVERING, q_score (-1 in LOST and RECOVERING), q_fails (QualityFail bits: 1 features,
//   2 grid cells, 4 forward-backward rate, 8 inlier ratio, 16 joint gate, 32 IMU rate, 64 IMU gap,
//   128 td change, 256 speed, 512 frozen image, 1024 visual lock-out), q_sigma_v (m/s, the velocity
//   covariance in its worst direction), q_features,
//   q_cells, q_pos_valid and q_vel_valid (what would be sent), q_poserr463 (posErr of ArduPilot
//   4.6.3 from our position variances, before its clamps), e1_flag, e1_a_lat (m/s^2, NaN below the
//   speed limit), e1_range (NaN until the window is full), img_brightness, img_blur (NaN without
//   images), q_caps (QualityCap bits: 1 few tracks and no landmark, 2 old landmarks; they hold the
//   state at DEGRADED; 4 velocity not observed), q_var_growth (growth rate of q_sigma_v^2 over the last
//   quality.velocity_observed.window_s in units of accel_noise_density^2, NaN until the window is full).
// With --inject (vio/inject.h) one more column at the very end: fault, the bits (1 << kind) of the
// faults active at the frame's camera time (1 blackout, 2 frozen, 4 outliers, 8 imu_gap, 16 td_step).
//
// The vio mode runs the same Pipeline as vio_live (vio/pipeline.h), fed in time order, so a replay
// and a live run of the same data give the same rows. --pace realtime|SPEED feeds it at the session's
// time scale (none, the default: as fast as possible); the result does not depend on it.
// ODOMETRY (vio/mavlink_odometry.h): --odometry-out FILE writes the messages; --udp [HOST:]PORT sends
// them over UDP (off unless given; HOST defaults to 127.0.0.1; any address that is not loopback needs
// --udp-allow-remote). A message that arrives says nothing about whether a flight controller fuses it.

#include "vio/camera_model.h"
#include "vio/config.h"
#include "vio/filter.h"
#include "vio/frontend.h"
#include "vio/inject.h"
#include "vio/mavlink_odometry.h"
#include "vio/msckf.h"
#include "vio/udp.h"
#include "vio/pipeline.h"
#include "vio/output.h"
#include "vio/quality.h"

#include <opencv2/core/utility.hpp>
#include <opencv2/imgcodecs.hpp>
#include "vio/imu_propagation.h"
#include "vio/session.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <set>
#include <iostream>
#include <limits>
#include <thread>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void usage() {
    std::cerr << "usage: vio_replay <session folder> --out trajectory.csv [--mode gt|imu|vio]\n"
                 "                  [--start seconds] [--duration seconds] [--features features.csv]\n"
                 "                  [--config file] ...  (default config/vio.yaml; later files override)\n"
                 "  --start     skip this many seconds from the first IMU sample (e.g. hand-carried part)\n"
                 "  --features  read feature tracks from this file instead of the session's images\n"
                 "  --inject    a fault, repeatable (vio/inject.h): blackout:T:D, frozen:T:D,\n"
                 "              outliers:T:D:SHARE:PX, imu_gap:T:D, td_step:T:MS (T in s from the first IMU sample)\n"
                 "  --odometry-out  also write MAVLink 2 ODOMETRY frames (vio mode), one per output row\n"
                 "  --udp       [host:]port: also send them over UDP (default host 127.0.0.1; any other\n"
                 "              address also needs --udp-allow-remote). Off unless given\n"
                 "  --sysid, --compid  MAVLink ids of those messages (default 1 and 197)\n"
                 "  --pace      none (default, as fast as possible), realtime, or a speed factor (2 = twice\n"
                 "              real time). The output does not depend on it; only the send timing does\n";
}

void write_row(std::ofstream& out, const vio::State& s) {
    char buf[256];
    std::snprintf(buf, sizeof(buf), "%lld,%.6f,%.6f,%.6f,%.9f,%.9f,%.9f,%.9f\n",
                  static_cast<long long>(s.t), s.p.x(), s.p.y(), s.p.z(), s.q.w(), s.q.x(),
                  s.q.y(), s.q.z());
    out << buf;
}

// Short summary of the session, to spot broken data before looking at any estimate.
void print_summary(const vio::Session& s) {
    const double dur = vio::to_sec(s.imu.back().t - s.imu.front().t);
    double max_imu_gap = 0, max_frame_gap = 0;
    for (size_t i = 1; i < s.imu.size(); ++i)
        max_imu_gap = std::max(max_imu_gap, vio::to_sec(s.imu[i].t - s.imu[i - 1].t));
    for (size_t i = 1; i < s.frames.size(); ++i)
        max_frame_gap = std::max(max_frame_gap, vio::to_sec(s.frames[i].t - s.frames[i - 1].t));
    size_t n_obs = 0;
    for (const auto& f : s.frames) n_obs += f.features.size();

    std::printf("session      %s\n", s.path.c_str());
    std::printf("duration     %.1f s\n", dur);
    std::printf("imu          %zu samples, %.1f Hz, max gap %.1f ms\n", s.imu.size(),
                (s.imu.size() - 1) / dur, max_imu_gap * 1e3);
    std::printf("camera       %zu frames, %s, %dx%d, max gap %.1f ms\n", s.frames.size(),
                s.camera.model.c_str(), s.camera.width, s.camera.height, max_frame_gap * 1e3);
    if (n_obs > 0)
        std::printf("features     %.1f per frame (tracks from a file, no images)\n",
                    static_cast<double>(n_obs) / s.frames.size());
    std::printf("ground truth %zu poses\n", s.ground_truth.size());
    std::printf("gravity      %.2f %.2f %.2f\n", s.gravity_world.x(), s.gravity_world.y(),
                s.gravity_world.z());
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        usage();
        return 1;
    }
    const std::string session_path = argv[1];
    std::string mode = "imu";
    std::string out_path;  // required: no default file in the current folder
    std::string features_file;
    std::vector<std::string> config_files;
    std::vector<vio::Fault> faults;
    double start_offset = 0;  // seconds after the first IMU sample
    double max_duration = 0;  // 0 = whole session
    vio::PublisherConfig pub_cfg;  // ODOMETRY to a file and/or UDP, one per output row (vio mode)
    double pace_speed = 0;         // 0: as fast as possible; > 0: real time x this
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--mode" && i + 1 < argc) {
            mode = argv[++i];
        } else if (a == "--out" && i + 1 < argc) {
            out_path = argv[++i];
        } else if (a == "--config" && i + 1 < argc) {
            config_files.push_back(argv[++i]);
        } else if (a == "--features" && i + 1 < argc) {
            features_file = argv[++i];
        } else if (a == "--inject" && i + 1 < argc) {
            try {
                faults.push_back(vio::parse_fault(argv[++i]));
            } catch (const std::exception& e) {
                std::cerr << "error: " << e.what() << "\n";
                return 1;
            }
        } else if (a == "--start" && i + 1 < argc) {
            start_offset = std::stod(argv[++i]);
        } else if (a == "--odometry-out" && i + 1 < argc) {
            pub_cfg.file = argv[++i];
        } else if (a == "--udp" && i + 1 < argc) {
            const std::string hp = argv[++i];
            const auto colon = hp.rfind(':');
            pub_cfg.udp_host = colon == std::string::npos ? "127.0.0.1" : hp.substr(0, colon);
            pub_cfg.udp_port = std::stoi(colon == std::string::npos ? hp : hp.substr(colon + 1));
        } else if (a == "--udp-allow-remote") {
            pub_cfg.allow_remote = true;
        } else if (a == "--sysid" && i + 1 < argc) {
            pub_cfg.sysid = static_cast<uint8_t>(std::stoi(argv[++i]));
        } else if (a == "--compid" && i + 1 < argc) {
            pub_cfg.compid = static_cast<uint8_t>(std::stoi(argv[++i]));
        } else if (a == "--pace" && i + 1 < argc) {
            const std::string pv = argv[++i];
            if (pv == "none") pace_speed = 0;
            else if (pv == "realtime") pace_speed = 1;
            else pace_speed = std::stod(pv);  // speed factor, e.g. 2 = twice real time
            if (pace_speed < 0) {
                usage();
                return 1;
            }
        } else if (a == "--duration" && i + 1 < argc) {
            max_duration = std::stod(argv[++i]);
        } else {
            usage();
            return 1;
        }
    }
    if (out_path.empty() || (mode != "gt" && mode != "imu" && mode != "vio")) {
        usage();
        return 1;
    }

    if (config_files.empty()) config_files.push_back("config/vio.yaml");
    vio::Session session;
    vio::PipelineConfig pcfg;
    double accel_shift_s = 0;  // accel delay compensation, used for sessions with an FC-filtered IMU
    try {
        session = vio::load_session(session_path, features_file);
        const YAML::Node cfg = vio::load_config(config_files);
        pcfg = vio::pipeline_config(cfg, session.imu_noise);
        const YAML::Node imu_cfg = cfg["imu"];
        if (imu_cfg && imu_cfg["accel_delay_compensation"] && imu_cfg["accel_delay_compensation"].as<bool>())
            accel_shift_s = (imu_cfg["accel_delay_ms"].as<double>(0) - imu_cfg["gyro_delay_ms"].as<double>(0)) * 1e-3;
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 1;
    }
    // Accel delay compensation (vio/imu_propagation.h), before anything reads the IMU.
    if (session.imu_fc_filtered && accel_shift_s != 0) {
        const size_t dropped = vio::shift_accel(session.imu, accel_shift_s);
        std::printf("imu          FC stream: accel shifted by %.1f ms onto the gyro (%zu samples dropped at the end)\n",
                    accel_shift_s * 1e3, dropped);
    }
    // Faults are timed from the first IMU sample of the session as loaded (before any gap is cut).
    const vio::Timestamp t_fault_ref = session.imu.empty() ? 0 : session.imu.front().t;
    vio::apply_session_faults(session, faults, t_fault_ref);
    print_summary(session);
    for (const auto& fl : faults) {
        const char* names[] = {"blackout", "frozen", "outliers", "imu_gap", "td_step"};
        char extra[96] = "";
        if (fl.kind == vio::Fault::TD_STEP) std::snprintf(extra, sizeof(extra), ", td step %.1f ms", fl.td_ms);
        if (fl.kind == vio::Fault::OUTLIERS)
            std::snprintf(extra, sizeof(extra), ", share %.2f, %.1f px", fl.share, fl.px);
        std::printf("fault        %s at %.2f s for %.2f s%s\n", names[fl.kind], fl.t_s, fl.dur_s, extra);
    }
    if (session.ground_truth.empty()) {
        std::cerr << "error: replay needs ground truth (start state, yaw reference or output)\n";
        return 1;
    }
    // Sessions with images run the tracker; feature sessions may start with frames without features.
    const bool run_tracker = mode == "vio" && !session.frames.front().image_path.empty();
    const bool any_features = std::any_of(session.frames.begin(), session.frames.end(),
                                          [](const vio::CameraFrame& f) { return !f.features.empty(); });
    if (mode == "vio" && !run_tracker && !any_features) {
        std::cerr << "error: vio mode needs feature tracks or images\n";
        return 1;
    }
    cv::setNumThreads(1);

    // Start at the first IMU sample after --start that has ground truth.
    const vio::Timestamp t_skip =
        session.imu.front().t + static_cast<vio::Timestamp>(start_offset * 1e9);
    vio::State start;
    size_t first_imu = 0;
    while (first_imu < session.imu.size() &&
           (session.imu[first_imu].t < t_skip ||
            !vio::interpolate_ground_truth(session.ground_truth, session.imu[first_imu].t, start)))
        ++first_imu;
    if (first_imu == session.imu.size()) {
        std::cerr << "error: IMU and ground truth do not overlap\n";
        return 1;
    }
    const vio::Timestamp t_start = session.imu[first_imu].t;
    const vio::Timestamp t_end =
        max_duration > 0 ? t_start + static_cast<vio::Timestamp>(max_duration * 1e9)
                         : session.imu.back().t;

    std::ofstream out(out_path);
    if (!out) {
        std::cerr << "error: cannot write " << out_path << "\n";
        return 1;
    }
    if (mode != "vio") {
        if (!pub_cfg.file.empty() || !pub_cfg.udp_host.empty()) {
            std::cerr << "error: --odometry-out and --udp need --mode vio\n";
            return 1;
        }
        out << "#timestamp [ns],p_x,p_y,p_z,q_w,q_x,q_y,q_z\n";
        vio::ImuPropagator prop(session.gravity_world);
        prop.reset(start);
        size_t n_out = 0;
        vio::replay(
            session,
            [&](const vio::ImuSample& m) {
                if (m.t >= t_start && m.t <= t_end) prop.add(m);
            },
            [&](const vio::CameraFrame& f) {
                if (f.t < t_start || f.t > t_end) return;
                vio::State s;
                if (mode == "gt") {
                    if (!vio::interpolate_ground_truth(session.ground_truth, f.t, s)) return;
                } else {
                    s = prop.predict(f.t);
                }
                write_row(out, s);
                ++n_out;
            });
        std::printf("mode         %s\n", mode.c_str());
        std::printf("output       %zu poses -> %s\n", n_out, out_path.c_str());
        return 0;
    }

    vio::OdometryPublisher publisher;
    if (!pub_cfg.file.empty() || !pub_cfg.udp_host.empty()) {
        std::string err;
        if (!publisher.open(pub_cfg, err)) {
            std::cerr << "error: " << err << "\n";
            return 1;
        }
        if (!pub_cfg.udp_host.empty())
            std::printf("udp          ODOMETRY to %s:%d (sysid %d, compid %d)\n", pub_cfg.udp_host.c_str(),
                        pub_cfg.udp_port, pub_cfg.sysid, pub_cfg.compid);
    }
    const bool fault_column = !faults.empty();
    out << vio::vio_csv_header(pcfg.quality_on, fault_column);

    vio::SensorSetup sensors;
    sensors.camera = session.camera;
    sensors.gravity_world = session.gravity_world;
    // Start reference from the ground truth: the yaw stands for the compass on the drone, the
    // position for the chosen origin (and the whole state with init_mode ground_truth).
    vio::Pipeline pipeline(pcfg, sensors, [&](vio::Timestamp t, vio::State& s) {
        return vio::interpolate_ground_truth(session.ground_truth, t, s);
    });
    pipeline.set_window(t_start, t_end);
    pipeline.set_faults(faults, t_fault_ref);
    pipeline.set_output([&](const vio::OutputRecord& r) {
        vio::write_vio_csv_row(out, r, fault_column);
        if (publisher.active())
            publisher.publish(vio::make_odometry(r, pcfg.filter.imu.gyro_noise_density, pcfg.rate_window_s));
    });
    if (session.baro.empty()) pipeline.close_baro();
    if (session.landed.empty()) pipeline.close_landed();

    // All measurements in time order (the pipeline orders them by itself; this is also the order
    // in which they would arrive live). Pacing: none (as fast as possible) or real time x speed.
    const auto wall0 = std::chrono::steady_clock::now();
    const vio::Timestamp t_pace0 = session.imu.front().t;
    auto pace = [&](vio::Timestamp t) {
        if (pace_speed <= 0) return;
        const auto due = wall0 + std::chrono::nanoseconds(static_cast<long long>((t - t_pace0) / pace_speed));
        std::this_thread::sleep_until(due);
    };
    size_t i = 0, k = 0, ib = 0, il = 0;
    const auto& imu = session.imu;
    const auto& frames = session.frames;
    constexpr vio::Timestamp kEnd = std::numeric_limits<vio::Timestamp>::max();
    while (i < imu.size() || k < frames.size() || ib < session.baro.size() || il < session.landed.size()) {
        const vio::Timestamp ti = i < imu.size() ? imu[i].t : kEnd;
        const vio::Timestamp tk = k < frames.size() ? frames[k].t : kEnd;
        const vio::Timestamp tb = ib < session.baro.size() ? session.baro[ib].first : kEnd;
        const vio::Timestamp tl = il < session.landed.size() ? session.landed[il].first : kEnd;
        const vio::Timestamp t = std::min({ti, tk, tb, tl});
        pace(t);
        if (t == ti) {
            pipeline.push_imu(imu[i++]);
        } else if (t == tk) {
            vio::InputFrame f;
            f.frame = frames[k++];
            pipeline.push_frame(std::move(f));
        } else if (t == tb) {
            pipeline.push_baro(session.baro[ib].first, session.baro[ib].second);
            ++ib;
        } else {
            pipeline.push_landed(session.landed[il].first, session.landed[il].second);
            ++il;
        }
    }
    pipeline.close_all();
    publisher.close();

    const vio::PipelineStats& st = pipeline.stats();
    const size_t n_out = st.n_out;
    std::printf("mode         %s\n", mode.c_str());
    if (st.t_init < 0) {
        std::cerr << "error: the filter never started (no still period for a static start?)\n";
        return 1;
    }
    std::printf("filter       started at %.2f s (%s), zero-velocity updates on %zu frames, "
                "%zu frames late, origin moved %zu times, %zu baro updates\n",
                vio::to_sec(st.t_init - session.imu.front().t), pcfg.filter.init_mode.c_str(),
                st.n_static, st.n_late, st.n_shifts, st.n_baro);
    auto per_frame = [&](size_t n) { return n_out ? static_cast<double>(n) / n_out : 0.0; };
    std::printf("features     per frame: %.1f in updates, %.1f rejected by chi2 (%.1f %%), "
                "%.1f without enough parallax\n",
                per_frame(st.n_used), per_frame(st.n_rejected),
                100.0 * st.n_rejected / std::max<size_t>(1, st.n_used + st.n_rejected), per_frame(st.n_no_geometry));
    std::printf("time         %.3f ms per update frame (propagation + updates), visual update "
                "%.3f ms (all of it: tracks, triangulation, update)",
                n_out ? st.ms_sum / n_out : 0.0, n_out ? st.ms_visual_sum / n_out : 0.0);
    if (run_tracker)
        std::printf(", tracker %.2f ms per camera frame (with PNG decoding)",
                    st.n_tracked ? st.ms_track_sum / st.n_tracked : 0.0);
    std::printf("\n");
    if (pcfg.quality_on && n_out > 0) {
        std::printf("quality      GOOD %.1f %%, DEGRADED %.1f %%, LOST %.1f %%", 100.0 * st.n_state[0] / n_out,
                    100.0 * st.n_state[1] / n_out, 100.0 * st.n_state[2] / n_out);
        if (st.n_state[3]) std::printf(", RECOVERING %.1f %%", 100.0 * st.n_state[3] / n_out);
        std::printf(" of update frames; low excitation flag on %.1f %% (of %zu frames with a full window)\n",
                    100.0 * st.n_e1 / std::max<size_t>(1, st.n_e1_window), st.n_e1_window);
    }
    const vio::InputStats& in = pipeline.input_stats();
    const size_t dropped = in.imu_duplicate + in.imu_disorder + in.imu_nonfinite + in.frame_duplicate +
                           in.frame_disorder + in.frame_nonfinite + in.frames_late_dropped + in.baro_disorder +
                           in.landed_disorder + in.frames_bad_image;
    if (dropped)
        std::printf("input        dropped: IMU %zu repeated, %zu out of order, %zu non-finite; frames %zu repeated, "
                    "%zu out of order, %zu non-finite, %zu late, %zu unreadable images (used as black frames); baro %zu, landed %zu\n",
                    in.imu_duplicate, in.imu_disorder, in.imu_nonfinite, in.frame_duplicate, in.frame_disorder,
                    in.frame_nonfinite, in.frames_late_dropped, in.frames_bad_image, in.baro_disorder, in.landed_disorder);
    if (st.n_frozen_skipped)
        std::printf("frozen       %zu update frames with frozen features not fused (filter.frozen_frames)\n", st.n_frozen_skipped);
    if (pcfg.msckf.iterations > 1)
        std::printf("iterated     %d iterations allowed on %zu of %zu update frames (guard %s)\n", pcfg.msckf.iterations,
                    st.n_iterated, n_out, pcfg.iteration_guard == vio::IterationGuard::EXCITATION ? "excitation" : "none");
    if (publisher.active() || publisher.stats().built) {
        const vio::PublisherStats& ps = publisher.stats();
        const double span = ps.last_t - ps.first_t;
        std::printf("odometry     %zu MAVLink ODOMETRY messages (%zu with quality -1), %.1f Hz, largest gap %.3f s",
                    ps.built, ps.invalid, span > 0 ? (ps.built - 1) / span : 0.0, ps.max_gap_s);
        if (!pub_cfg.file.empty()) std::printf(", file %s", pub_cfg.file.c_str());
        if (!pub_cfg.udp_host.empty())
            std::printf(", UDP sent %zu, failed %zu (%zu refused: no receiver)", ps.udp_sent, ps.udp_failed, ps.udp_refused);
        std::printf("\n");
    }
    if (pcfg.recovery.enabled) std::printf("recovery     %zu restarts after a visual lock-out\n", st.n_recoveries);
    std::printf("output       %zu poses -> %s\n", n_out, out_path.c_str());
    return 0;
}
