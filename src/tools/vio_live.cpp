// vio_live: the VIO pipeline on measurements as they arrive (vio/live.h), with the same output as
// vio_replay (CSV, optional MAVLink ODOMETRY to a file and/or UDP).
//
// Input, one of:
//   --session DIR   a recorded session played by two source threads (FC link: IMU, baro, landed;
//                   camera: frames, images decoded in that thread), paced with --pace. The start
//                   reference (yaw, origin) comes from the session's ground truth, as in vio_replay.
//                   For checking the live path against the replay: same session, same output.
//   --listen PORT   a TCP sender on 127.0.0.1 with the "VS" protocol (vio/live.h): sim/live_bridge.py
//                   (SITL + Gazebo) or tools/stream_session.py. Needs --calibration DIR (a folder with
//                   mav0/imu0/sensor.yaml, mav0/cam0/sensor.yaml and session.yaml). Start references
//                   come from the stream (type 7).
//
// Live behaviour (both inputs): bounded queues per stream (--queue-imu, --queue-frames, --overflow
// drop|block), a stalled stream holds the others back at most --max-wait seconds of IMU time, at most
// --max-pending frames wait for the IMU. Ctrl-C (SIGINT) or SIGTERM: stops the sources, processes what
// is queued, writes the summary and exits 0.
//
// Safety: ODOMETRY goes only to loopback unless --udp-allow-remote is given. vio_live never sends
// anything else (no commands, no parameters). An ODOMETRY stream reaching SITL is an interface test.

#include "vio/config.h"
#include "vio/live.h"
#include "vio/output.h"
#include "vio/pipeline.h"
#include "vio/session.h"
#include "vio/udp.h"

#include <opencv2/core/utility.hpp>

#include <algorithm>
#include <atomic>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {

std::atomic<bool> g_stop{false};
void on_signal(int) { g_stop = true; }

void usage() {
    std::cerr <<
        "usage: vio_live (--session DIR | --listen PORT --calibration DIR) --out trajectory.csv\n"
        "                [--config file] ... (default config/vio.yaml; later files override)\n"
        "                [--pace none|realtime|SPEED] (session input; default realtime)\n"
        "                [--camera-latency-ms MS] (session input: frames arrive this late; default 0)\n"
        "                [--odometry-out file] [--udp [host:]port] [--udp-allow-remote] [--sysid N] [--compid N]\n"
        "                [--queue-imu N] [--queue-frames N] [--overflow drop|block] [--max-wait S]\n"
        "                [--max-pending N] [--duration S] [--inject FAULT] ...\n";
}

double percentile(std::vector<float> v, double p) {
    if (v.empty()) return -1;
    std::sort(v.begin(), v.end());
    return v[static_cast<size_t>(std::min<double>(v.size() - 1, p * (v.size() - 1) + 0.5))];
}

}  // namespace

int main(int argc, char** argv) {
    std::string session_path, calibration_path, out_path;
    int listen_port = -1;
    std::vector<std::string> config_files;
    std::vector<vio::Fault> faults;
    vio::PublisherConfig pub_cfg;
    vio::BusConfig bus_cfg;
    double pace_speed = 1, camera_latency_ms = 0, max_wait_s = 0.15, duration_s = 0;
    size_t max_pending = 60;
    bool overflow_given = false;
    try {
        for (int i = 1; i < argc; ++i) {
            const std::string a = argv[i];
            auto next = [&]() -> std::string {
                if (i + 1 >= argc) throw std::runtime_error(a + " needs a value");
                return argv[++i];
            };
            if (a == "--session") session_path = next();
            else if (a == "--listen") listen_port = std::stoi(next());
            else if (a == "--calibration") calibration_path = next();
            else if (a == "--out") out_path = next();
            else if (a == "--config") config_files.push_back(next());
            else if (a == "--inject") faults.push_back(vio::parse_fault(next()));
            else if (a == "--pace") {
                const std::string v = next();
                pace_speed = v == "none" ? 0 : v == "realtime" ? 1 : std::stod(v);
            } else if (a == "--camera-latency-ms") camera_latency_ms = std::stod(next());
            else if (a == "--odometry-out") pub_cfg.file = next();
            else if (a == "--udp") {
                const std::string hp = next();
                const auto colon = hp.rfind(':');
                pub_cfg.udp_host = colon == std::string::npos ? "127.0.0.1" : hp.substr(0, colon);
                pub_cfg.udp_port = std::stoi(colon == std::string::npos ? hp : hp.substr(colon + 1));
            } else if (a == "--udp-allow-remote") pub_cfg.allow_remote = true;
            else if (a == "--sysid") pub_cfg.sysid = static_cast<uint8_t>(std::stoi(next()));
            else if (a == "--compid") pub_cfg.compid = static_cast<uint8_t>(std::stoi(next()));
            else if (a == "--queue-imu") bus_cfg.imu_capacity = std::stoul(next());
            else if (a == "--queue-frames") bus_cfg.frame_capacity = std::stoul(next());
            else if (a == "--overflow") {
                const std::string v = next();
                if (v != "drop" && v != "block") throw std::runtime_error("--overflow drop or block");
                bus_cfg.overflow = v == "drop" ? vio::Overflow::DROP : vio::Overflow::BLOCK;
                overflow_given = true;
            } else if (a == "--max-wait") max_wait_s = std::stod(next());
            else if (a == "--max-pending") max_pending = std::stoul(next());
            else if (a == "--duration") duration_s = std::stod(next());
            else {
                usage();
                return 1;
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        usage();
        return 1;
    }
    if (out_path.empty() || (session_path.empty() == (listen_port < 0)) ||
        (listen_port >= 0 && calibration_path.empty())) {
        usage();
        return 1;
    }
    if (config_files.empty()) config_files.push_back("config/vio.yaml");
    // Recorded data has no real-time constraint unless it is paced: then nothing is dropped.
    bool max_wait_given = false;
    for (int i = 1; i < argc; ++i) max_wait_given |= std::string(argv[i]) == "--max-wait";
    if (!overflow_given && !session_path.empty() && pace_speed <= 0) bus_cfg.overflow = vio::Overflow::BLOCK;
    // A TCP sender is held back by the socket when the bus is full (back-pressure): the sender, which
    // knows whether it is live, decides what to drop.
    if (!overflow_given && listen_port >= 0) bus_cfg.overflow = vio::Overflow::BLOCK;
    // Unpaced recorded data: the threads run at any relative speed, so a stream is never "stale";
    // wait for it (deterministic, the same output as vio_replay).
    if (!max_wait_given && !session_path.empty() && pace_speed <= 0) max_wait_s = 0;

    vio::Session session;
    vio::PipelineConfig pcfg;
    try {
        session = session_path.empty() ? vio::load_calibration(calibration_path) : vio::load_session(session_path);
        pcfg = vio::pipeline_config(vio::load_config(config_files), session.imu_noise);
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 1;
    }
    if (!session_path.empty() && session.ground_truth.empty()) {
        std::cerr << "error: --session needs ground truth for the start reference (yaw, origin)\n";
        return 1;
    }
    if (session.imu_fc_filtered)
        std::printf("imu          note: FC-filtered IMU; the accel delay compensation of vio_replay is not applied live\n");
    cv::setNumThreads(1);

    std::ofstream out(out_path);
    if (!out) {
        std::cerr << "error: cannot write " << out_path << "\n";
        return 1;
    }
    vio::OdometryPublisher publisher;
    if (!pub_cfg.file.empty() || !pub_cfg.udp_host.empty()) {
        std::string err;
        if (!publisher.open(pub_cfg, err)) {
            std::cerr << "error: " << err << "\n";
            return 1;
        }
    }
    const bool fault_column = !faults.empty();
    out << vio::vio_csv_header(pcfg.quality_on, fault_column);

    vio::SensorSetup sensors;
    sensors.camera = session.camera;
    sensors.gravity_world = session.gravity_world;
    vio::ReferenceStore refs;
    vio::InitReference init_ref;
    if (!session_path.empty())
        init_ref = [&](vio::Timestamp t, vio::State& s) { return vio::interpolate_ground_truth(session.ground_truth, t, s); };
    else
        init_ref = [&](vio::Timestamp t, vio::State& s) { return refs.lookup(t, s); };
    vio::Pipeline pipeline(pcfg, sensors, init_ref);
    pipeline.set_max_wait(max_wait_s);
    pipeline.set_max_pending_frames(max_pending);
    if (!session.imu.empty()) pipeline.set_faults(faults, session.imu.front().t);
    vio::Timestamp t_first = -1;
    pipeline.set_output([&](const vio::OutputRecord& r) {
        vio::write_vio_csv_row(out, r, fault_column);
        if (publisher.active())
            publisher.publish(vio::make_odometry(r, pcfg.filter.imu.gyro_noise_density, pcfg.rate_window_s));
        if (t_first < 0) t_first = r.state.t;
        if (duration_s > 0 && vio::to_sec(r.state.t - t_first) > duration_s) g_stop = true;
    });

    vio::LiveRunner runner(pipeline, bus_cfg);
    runner.set_reference_store(&refs);
    if (!session_path.empty()) {
        vio::PaceClock clock{std::chrono::steady_clock::now(), session.imu.front().t, pace_speed};
        runner.add_source(std::make_unique<vio::SessionImuSource>(session, clock));
        runner.add_source(std::make_unique<vio::SessionCameraSource>(session, clock, camera_latency_ms));
        if (session.baro.empty()) pipeline.close_baro();
        if (session.landed.empty()) pipeline.close_landed();
    } else {
        auto src = std::make_unique<vio::StreamSource>(listen_port);
        std::string err;
        if (!src->listen(err)) {
            std::cerr << "error: " << err << "\n";
            return 1;
        }
        std::printf("listen       127.0.0.1:%d (VS stream protocol)\n", src->port());
        std::fflush(stdout);
        runner.add_source(std::move(src));
    }
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    const auto wall0 = std::chrono::steady_clock::now();
    runner.start();
    // Stop on a signal or --duration; otherwise run until the sources end.
    std::thread watcher([&] {
        while (!g_stop) std::this_thread::sleep_for(std::chrono::milliseconds(50));
        runner.request_stop();
    });
    runner.join();
    g_stop = true;
    watcher.join();
    publisher.close();
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();

    const vio::PipelineStats& st = pipeline.stats();
    const vio::InputStats& in = pipeline.input_stats();
    const vio::LiveStats ls = runner.stats();
    std::printf("run          %.1f s wall clock, %zu messages, %zu outputs\n", wall, ls.messages, st.n_out);
    std::printf("input        IMU %zu, frames %zu, baro %zu, landed %zu\n", in.imu, in.frames, in.baro, in.landed);
    std::printf("dropped      queue full: IMU %zu, frames %zu, other %zu (high water %zu / %zu / %zu)\n", ls.bus.dropped[0],
                ls.bus.dropped[1], ls.bus.dropped[2], ls.bus.high_water[0], ls.bus.high_water[1], ls.bus.high_water[2]);
    std::printf("checks       IMU %zu repeated, %zu out of order, %zu non-finite; frames %zu repeated, %zu out of order, "
                "%zu non-finite, %zu late, %zu overflow, %zu unreadable images, %zu before start\n",
                in.imu_duplicate, in.imu_disorder, in.imu_nonfinite, in.frame_duplicate, in.frame_disorder, in.frame_nonfinite,
                in.frames_late_dropped, in.frames_overflow, in.frames_bad_image, in.frames_before_init);
    if (st.latency_ms.empty())
        std::printf("latency      NOT MEASURED (no output)\n");
    else
        std::printf("latency      frame arrival to output: median %.2f ms, p95 %.2f ms, max %.2f ms\n",
                    percentile(st.latency_ms, 0.5), percentile(st.latency_ms, 0.95), percentile(st.latency_ms, 1.0));
    if (st.n_out)
        std::printf("quality      GOOD %.1f %%, DEGRADED %.1f %%, LOST %.1f %%, RECOVERING %.1f %% of update frames\n",
                    100.0 * st.n_state[0] / st.n_out, 100.0 * st.n_state[1] / st.n_out, 100.0 * st.n_state[2] / st.n_out,
                    100.0 * st.n_state[3] / st.n_out);
    if (publisher.stats().built) {
        const vio::PublisherStats& ps = publisher.stats();
        const double span = ps.last_t - ps.first_t;
        std::printf("odometry     %zu messages (%zu with quality -1), %.1f Hz, largest gap %.3f s (wall %.3f s)",
                    ps.built, ps.invalid, span > 0 ? (ps.built - 1) / span : 0.0, ps.max_gap_s, ps.max_wall_gap_s);
        if (!pub_cfg.udp_host.empty())
            std::printf(", UDP sent %zu, failed %zu (%zu refused)", ps.udp_sent, ps.udp_failed, ps.udp_refused);
        std::printf("\n");
    }
    if (st.t_init < 0) {
        std::cerr << "warning: the filter never started (no start reference, or no still period)\n";
        return listen_port >= 0 ? 0 : 1;
    }
    std::printf("output       %zu poses -> %s\n", st.n_out, out_path.c_str());
    return 0;
}
