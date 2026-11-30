// The streaming pipeline (vio/pipeline.h) on synthetic sensor streams (tests/synthetic.h):
//   - arrival order does not matter: IMU ahead of the camera, camera ahead of the IMU, random chunks
//     of both all give exactly the outputs of the in-order (replay) push;
//   - input checks: repeated IMU samples and repeated frames are dropped and counted and change
//     nothing; out-of-order and non-finite samples are dropped and counted, the state stays finite;
//   - motion: constant velocity, weave (changing acceleration), weave with rotation, hover: the
//     estimate stays near the truth and the velocity covariance covers the error (NEES);
//   - dropped and irregular camera frames, an IMU gap (flagged by the monitor), a camera blackout and
//     the recovery after it (LOST, RECOVERING, GOOD; nothing sent before GOOD), a frozen camera (its
//     frames are not fused), a constant camera time offset (td estimated);
//   - live rules: a stalled camera stops holding the IMU back after max_wait, a frame that comes in
//     after the filter passed its time is dropped (never processed out of order), frames waiting for
//     a stopped IMU are bounded, close_all processes what is pending.

#include "synthetic.h"

#include "vio/quality.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>

namespace {

int failures = 0;

void check(bool ok, const char* what, double value = 0) {
    std::printf("%s %-70s %.4g\n", ok ? "ok  " : "FAIL", what, value);
    if (!ok) ++failures;
}

struct Run {
    std::vector<vio::OutputRecord> out;
    vio::InputStats in;
    vio::PipelineStats st;
};

Run run(const vio::Session& s, const std::function<void(vio::Pipeline&)>& feed, vio::PipelineConfig cfg = synth::pipeline_config(),
        double max_wait = 0, size_t max_pending = 0) {
    Run r;
    vio::Pipeline p(cfg, synth::sensors(s), [&](vio::Timestamp t, vio::State& g) {
        return vio::interpolate_ground_truth(s.ground_truth, t, g);
    });
    p.set_max_wait(max_wait);
    p.set_max_pending_frames(max_pending);
    p.set_output([&](const vio::OutputRecord& o) { r.out.push_back(o); });
    feed(p);
    r.in = p.input_stats();
    r.st = p.stats();
    return r;
}

bool same(const std::vector<vio::OutputRecord>& a, const std::vector<vio::OutputRecord>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        const auto &x = a[i], &y = b[i];
        if (x.state.t != y.state.t || x.state.p != y.state.p || x.state.v != y.state.v ||
            x.state.q.coeffs() != y.state.q.coeffs() || x.C != y.C || x.td != y.td || x.qn.q.state != y.qn.q.state ||
            x.qn.q.score != y.qn.q.score || x.k.n_msckf != y.k.n_msckf)
            return false;
    }
    return true;
}

// Interleaves IMU and frames with the IMU lead (s, may be negative) and random chunking.
void push_shifted(vio::Pipeline& p, const vio::Session& s, double lead_s, unsigned seed = 0) {
    std::mt19937 rng(seed);
    const auto lead = static_cast<vio::Timestamp>(lead_s * 1e9);
    size_t i = 0, k = 0;
    while (i < s.imu.size() || k < s.frames.size()) {
        const bool imu_next = k == s.frames.size() || (i < s.imu.size() && s.imu[i].t - lead <= s.frames[k].t);
        const int chunk = seed ? 1 + static_cast<int>(rng() % 7) : 1;
        for (int c = 0; c < chunk; ++c) {
            if (imu_next && i < s.imu.size()) {
                p.push_imu(s.imu[i++]);
            } else if (!imu_next && k < s.frames.size()) {
                vio::InputFrame f;
                f.frame = s.frames[k++];
                p.push_frame(std::move(f));
            }
        }
    }
    p.close_all();
}

// NaN when the output time is outside the ground truth (the last frame + td can be past its end).
double vel_err(const vio::OutputRecord& o, const vio::Session& s) {
    vio::State g;
    if (!vio::interpolate_ground_truth(s.ground_truth, o.state.t, g)) return std::numeric_limits<double>::quiet_NaN();
    return (o.state.v - g.v).norm();
}

double vel_nees(const vio::OutputRecord& o, const vio::Session& s) {
    vio::State g;
    if (!vio::interpolate_ground_truth(s.ground_truth, o.state.t, g)) return std::numeric_limits<double>::quiet_NaN();
    const Eigen::Vector3d e = o.state.v - g.v;
    return e.dot(o.C.block<3, 3>(6, 6).ldlt().solve(e));
}

bool all_finite(const Run& r) {
    for (const auto& o : r.out)
        if (!o.state.p.allFinite() || !o.state.v.allFinite() || !o.C.allFinite()) return false;
    return !r.out.empty();
}

void test_order() {
    const vio::Session s = synth::make_session(synth::weave(), 12);
    const Run ref = run(s, [&](vio::Pipeline& p) { synth::push_in_order(p, s); });
    check(ref.out.size() > 50, "in-order push: outputs", static_cast<double>(ref.out.size()));
    const Run imu_ahead = run(s, [&](vio::Pipeline& p) { push_shifted(p, s, 0.5); });
    const Run cam_ahead = run(s, [&](vio::Pipeline& p) { push_shifted(p, s, -0.5); });
    const Run chunks = run(s, [&](vio::Pipeline& p) { push_shifted(p, s, 0.05, 7); });
    const Run chunks2 = run(s, [&](vio::Pipeline& p) { push_shifted(p, s, -0.2, 11); });
    check(same(ref.out, imu_ahead.out), "IMU 0.5 s ahead of the camera: identical outputs");
    check(same(ref.out, cam_ahead.out), "camera 0.5 s ahead of the IMU: identical outputs");
    check(same(ref.out, chunks.out) && same(ref.out, chunks2.out), "random chunks of both streams: identical outputs");
    // Baro as a third stream, late or early: identical too.
    vio::Session sb = s;
    for (size_t i = 0; i < s.imu.size(); i += 20) sb.baro.emplace_back(s.imu[i].t, 40.0 + 0.1 * std::sin(i * 0.01));
    const Run b_ref = run(sb, [&](vio::Pipeline& p) {
        size_t i = 0, k = 0, j = 0;
        while (i < sb.imu.size() || k < sb.frames.size() || j < sb.baro.size()) {
            const vio::Timestamp ti = i < sb.imu.size() ? sb.imu[i].t : std::numeric_limits<vio::Timestamp>::max();
            const vio::Timestamp tk = k < sb.frames.size() ? sb.frames[k].t : std::numeric_limits<vio::Timestamp>::max();
            const vio::Timestamp tj = j < sb.baro.size() ? sb.baro[j].first : std::numeric_limits<vio::Timestamp>::max();
            if (ti <= tk && ti <= tj) p.push_imu(sb.imu[i++]);
            else if (tj <= tk) p.push_baro(sb.baro[j].first, sb.baro[j].second), ++j;
            else {
                vio::InputFrame f;
                f.frame = sb.frames[k++];
                p.push_frame(std::move(f));
            }
        }
        p.close_all();
    });
    const Run b_late = run(sb, [&](vio::Pipeline& p) {
        size_t j = 0;
        // Baro arrives 0.3 s late in bursts.
        size_t i = 0, k = 0;
        while (i < sb.imu.size() || k < sb.frames.size()) {
            if (k == sb.frames.size() || (i < sb.imu.size() && sb.imu[i].t <= sb.frames[k].t)) p.push_imu(sb.imu[i++]);
            else {
                vio::InputFrame f;
                f.frame = sb.frames[k++];
                p.push_frame(std::move(f));
            }
            const vio::Timestamp now = i < sb.imu.size() ? sb.imu[i].t : std::numeric_limits<vio::Timestamp>::max();
            while (j < sb.baro.size() && sb.baro[j].first + 300'000'000LL <= now) p.push_baro(sb.baro[j].first, sb.baro[j].second), ++j;
        }
        while (j < sb.baro.size()) p.push_baro(sb.baro[j].first, sb.baro[j].second), ++j;
        p.close_all();
    });
    check(b_ref.st.n_baro > 0 && same(b_ref.out, b_late.out), "baro 0.3 s late: identical outputs (frames wait for it)",
          static_cast<double>(b_ref.st.n_baro));
}

void test_input_checks() {
    const vio::Session s = synth::make_session(synth::weave(), 8);
    const Run ref = run(s, [&](vio::Pipeline& p) { synth::push_in_order(p, s); });
    vio::Session dup = s;
    dup.imu.clear();
    for (size_t i = 0; i < s.imu.size(); ++i) {
        dup.imu.push_back(s.imu[i]);
        if (i % 50 == 0) dup.imu.push_back(s.imu[i]);  // repeated sample
    }
    const Run rd = run(dup, [&](vio::Pipeline& p) {
        size_t i = 0, k = 0;
        while (i < dup.imu.size() || k < dup.frames.size()) {
            if (k == dup.frames.size() || (i < dup.imu.size() && dup.imu[i].t <= dup.frames[k].t)) p.push_imu(dup.imu[i++]);
            else {
                vio::InputFrame f;
                f.frame = dup.frames[k];
                p.push_frame(f);
                if (k % 10 == 0) p.push_frame(f);  // repeated frame
                ++k;
            }
        }
        p.close_all();
    });
    check(rd.in.imu_duplicate == (s.imu.size() + 49) / 50 && rd.in.frame_duplicate > 0 && same(ref.out, rd.out),
          "repeated IMU samples and frames: dropped, counted, output unchanged", static_cast<double>(rd.in.imu_duplicate));
    const Run rbad = run(s, [&](vio::Pipeline& p) {
        size_t i = 0, k = 0;
        while (i < s.imu.size() || k < s.frames.size()) {
            if (k == s.frames.size() || (i < s.imu.size() && s.imu[i].t <= s.frames[k].t)) {
                vio::ImuSample m = s.imu[i];
                if (i % 97 == 5) m.accel.x() = std::numeric_limits<double>::quiet_NaN();
                p.push_imu(m);
                if (i % 211 == 7 && i > 2) p.push_imu(s.imu[i - 2]);  // from the past
                ++i;
            } else {
                vio::InputFrame f;
                f.frame = s.frames[k++];
                if (k % 37 == 3 && !f.frame.features.empty()) f.frame.features[0].uv.x() = std::numeric_limits<double>::infinity();
                p.push_frame(std::move(f));
            }
        }
        p.close_all();
    });
    check(rbad.in.imu_nonfinite > 0 && rbad.in.imu_disorder > 0 && rbad.in.frame_nonfinite > 0 && all_finite(rbad),
          "NaN IMU, IMU from the past, inf pixel: dropped, counted, state finite",
          static_cast<double>(rbad.in.imu_nonfinite + rbad.in.imu_disorder + rbad.in.frame_nonfinite));
    // A frame older than the previous one.
    const Run rold = run(s, [&](vio::Pipeline& p) {
        size_t i = 0, k = 0;
        while (i < s.imu.size() || k < s.frames.size()) {
            if (k == s.frames.size() || (i < s.imu.size() && s.imu[i].t <= s.frames[k].t)) p.push_imu(s.imu[i++]);
            else {
                vio::InputFrame f;
                f.frame = s.frames[k++];
                p.push_frame(f);
                if (k == 30) {
                    vio::InputFrame old;
                    old.frame = s.frames[20];
                    p.push_frame(old);
                }
            }
        }
        p.close_all();
    });
    check(rold.in.frame_disorder == 1 && same(ref.out, rold.out), "frame older than the previous one: dropped, output unchanged");
    // Images that cannot be used (a missing file, the wrong size, colour): black frames, counted,
    // never passed to the tracker (it asserted on them), the state stays finite.
    const Run rimg = run(s, [&](vio::Pipeline& p) {
        size_t i = 0, k = 0;
        while (i < s.imu.size() || k < s.frames.size()) {
            if (k == s.frames.size() || (i < s.imu.size() && s.imu[i].t <= s.frames[k].t)) {
                p.push_imu(s.imu[i++]);
                continue;
            }
            vio::InputFrame f;
            f.frame = s.frames[k];
            f.frame.features.clear();
            if (k == 5) f.frame.image_path = "/nonexistent/frame.png";  // OpenCV prints one warning
            else if (k % 2 == 1) f.image = cv::Mat::zeros(10, 10, CV_8UC1);
            else f.image = cv::Mat::zeros(480, 640, CV_8UC3);
            ++k;
            p.push_frame(std::move(f));
        }
        p.close_all();
    });
    check(rimg.in.frames_bad_image == s.frames.size() && all_finite(rimg) && !rimg.out.empty(),
          "unreadable, wrong-size and colour images: black frames, counted, state finite",
          static_cast<double>(rimg.in.frames_bad_image));
}

void test_motion() {
    struct Case {
        const char* name;
        synth::Motion m;
        double max_err, max_nees;
    };
    const Case cases[] = {{"constant velocity", synth::constant_velocity(8), 0.6, 1e9},
                          {"weave (changing acceleration)", synth::weave(), 0.3, 16.3},
                          {"weave with rotation", synth::weave_rotating(), 0.3, 16.3},
                          {"hover", synth::hover(), 0.2, 16.3}};
    for (const auto& c : cases) {
        const vio::Session s = synth::make_session(c.m, 20);
        const Run r = run(s, [&](vio::Pipeline& p) { synth::push_in_order(p, s); });
        double emax = 0, nees_sum = 0;
        int n = 0;
        for (const auto& o : r.out) {
            if (vio::to_sec(o.state.t - synth::kT0) < 5 || std::isnan(vel_err(o, s))) continue;
            emax = std::max(emax, vel_err(o, s));
            nees_sum += vel_nees(o, s);
            ++n;
        }
        const double nees = n ? nees_sum / n : 0;
        char what[160];
        std::snprintf(what, sizeof(what), "%s: velocity error after 5 s at most %.1f m/s (mean NEES %.2f)", c.name, c.max_err, nees);
        check(all_finite(r) && emax < c.max_err && nees < c.max_nees, what, emax);
    }
}

void test_degraded_inputs() {
    const vio::Session s = synth::make_session(synth::weave(), 20);
    // Every third frame missing.
    vio::Session drop = s;
    drop.frames.clear();
    for (size_t k = 0; k < s.frames.size(); ++k)
        if (k % 3 != 2) drop.frames.push_back(s.frames[k]);
    const Run rd = run(drop, [&](vio::Pipeline& p) { synth::push_in_order(p, drop); });
    const double e_drop = vel_err(rd.out[rd.out.size() - 2], s);
    check(all_finite(rd) && e_drop < 0.3, "every third frame dropped: still converged", e_drop);
    // Irregular arrival: frames delayed by 0-80 ms (the stamps are right).
    const Run ri = run(s, [&](vio::Pipeline& p) {
        std::mt19937 rng(5);
        std::vector<std::pair<vio::Timestamp, size_t>> arr;
        for (size_t k = 0; k < s.frames.size(); ++k) arr.emplace_back(s.frames[k].t + static_cast<vio::Timestamp>(rng() % 80) * 1'000'000LL, k);
        std::sort(arr.begin(), arr.end(), [](auto& a, auto& b) { return a.second < b.second; });  // frames stay in order
        size_t i = 0, k = 0;
        while (i < s.imu.size() || k < arr.size()) {
            if (k == arr.size() || (i < s.imu.size() && s.imu[i].t <= std::max(arr[k].first, k ? arr[k - 1].first : 0))) p.push_imu(s.imu[i++]);
            else {
                vio::InputFrame f;
                f.frame = s.frames[arr[k++].second];
                p.push_frame(std::move(f));
            }
        }
        p.close_all();
    });
    const Run ref = run(s, [&](vio::Pipeline& p) { synth::push_in_order(p, s); });
    check(same(ref.out, ri.out), "frames arriving 0-80 ms late (irregular): identical outputs");
    // IMU gap of 0.3 s at 10 s.
    vio::Session gap = s;
    gap.imu.erase(std::remove_if(gap.imu.begin(), gap.imu.end(), [](const vio::ImuSample& m) {
                      const double t = vio::to_sec(m.t - synth::kT0);
                      return t > 10.0 && t < 10.3;
                  }), gap.imu.end());
    const Run rg = run(gap, [&](vio::Pipeline& p) { synth::push_in_order(p, gap); });
    bool flagged = false;
    for (const auto& o : rg.out) flagged |= (o.qn.q.fails & vio::FAIL_IMU_GAP) != 0;
    check(all_finite(rg) && flagged, "IMU gap of 0.3 s: flagged by the monitor, state finite");
    // Camera blackout 9-12 s: frames without features, then the images come back.
    vio::Session blk = s;
    for (auto& f : blk.frames) {
        const double t = vio::to_sec(f.t - synth::kT0);
        if (t > 9 && t < 12) f.features.clear();
    }
    const Run rb = run(blk, [&](vio::Pipeline& p) { synth::push_in_order(p, blk); });
    bool not_good = false, good_after = false;
    double err_end = 0;
    for (const auto& o : rb.out) {
        const double t = vio::to_sec(o.state.t - synth::kT0);
        if (t > 10 && t < 12) not_good |= o.qn.q.state != vio::QualityState::GOOD;
        if (t > 18) good_after |= o.qn.q.state == vio::QualityState::GOOD;
        if (!std::isnan(vel_err(o, s))) err_end = vel_err(o, s);
    }
    check(not_good && good_after && err_end < 0.3, "camera blackout 3 s: not GOOD during it, GOOD again later, converged", err_end);
    bool recovering = false, sent_while_invalid = false;
    for (const auto& o : rb.out) {
        const auto st = o.qn.q.state;
        recovering |= st == vio::QualityState::RECOVERING;
        if (st == vio::QualityState::LOST || st == vio::QualityState::RECOVERING)
            sent_while_invalid |= o.decision.position_valid || o.decision.velocity_valid || o.decision.quality != -1;
    }
    check(recovering && !sent_while_invalid, "blackout: LOST, then RECOVERING before GOOD; nothing valid sent in either");
    // Frozen camera 10-16 s: the frame of 10 s repeated (a stuck buffer), then the images come back.
    vio::Session frz = s;
    const vio::CameraFrame* held = nullptr;
    for (auto& f : frz.frames) {
        const double t = vio::to_sec(f.t - synth::kT0);
        if (t >= 10 && t < 16) {
            if (!held) held = &f;
            else f.features = held->features;
        }
    }
    auto frozen_run = [&](bool skip) {
        vio::PipelineConfig c = synth::pipeline_config();
        c.skip_frozen_frames = skip;
        return run(frz, [&](vio::Pipeline& p) { synth::push_in_order(p, frz); }, c);
    };
    auto worst_after = [&](const Run& r) {
        double e = 0;
        for (const auto& o : r.out)
            if (vio::to_sec(o.state.t - synth::kT0) > 16 && !std::isnan(vel_err(o, s))) e = std::max(e, vel_err(o, s));
        return e;
    };
    const Run fs = frozen_run(true), ff = frozen_run(false);
    check(fs.st.n_frozen_skipped > 40 && ff.st.n_frozen_skipped == 0 && all_finite(fs),
          "frozen camera 6 s: frozen update frames detected and not fused", static_cast<double>(fs.st.n_frozen_skipped));
    check(worst_after(fs) < 0.5 && worst_after(fs) <= worst_after(ff),
          "frozen camera: velocity error after it below 0.5 m/s, not worse than fusing them", worst_after(fs));
    std::printf("     (frozen frames fused instead: worst velocity error after it %.3f m/s)\n", worst_after(ff));
    // Camera time offset of 8 ms (stamps 8 ms early): td is estimated online.
    const vio::Session off = synth::make_session(synth::weave_rotating(), 30, 0.3, 1, 0.008);
    const Run ro = run(off, [&](vio::Pipeline& p) { synth::push_in_order(p, off); });
    const double td_ms = ro.out.back().td * 1e3;
    check(all_finite(ro) && std::abs(td_ms - 8) < 4, "camera clock 8 ms early: td estimate within 4 ms (ms)", td_ms);
}

void test_live_rules() {
    const vio::Session s = synth::make_session(synth::weave(), 10);
    // Camera stalls at 5 s (nothing comes for 2 s), IMU goes on; then one old frame comes in.
    const Run r = run(
        s,
        [&](vio::Pipeline& p) {
            size_t i = 0, k = 0;
            size_t max_pending = 0;
            const vio::Timestamp stall0 = synth::kT0 + 5'000'000'000LL, stall1 = synth::kT0 + 7'000'000'000LL;
            vio::InputFrame held;
            bool have_held = false;
            while (i < s.imu.size() || k < s.frames.size()) {
                if (k == s.frames.size() || (i < s.imu.size() && s.imu[i].t <= s.frames[k].t)) {
                    p.push_imu(s.imu[i++]);
                    max_pending = std::max(max_pending, p.pending_imu());
                    if (have_held && s.imu[i - 1].t >= stall1 - 20'000'000LL) {  // before the next frame (7.0 s)
                        p.push_frame(held);  // the stalled frame finally arrives, far too late
                        have_held = false;
                    }
                } else {
                    vio::InputFrame f;
                    f.frame = s.frames[k++];
                    if (f.frame.t >= stall0 && f.frame.t < stall1) {
                        if (!have_held) held = f, have_held = true;
                        continue;
                    }
                    p.push_frame(std::move(f));
                }
            }
            p.close_all();
            check(max_pending < 60, "camera stalled 2 s: IMU still goes to the filter (pending IMU samples, max)",
                  static_cast<double>(max_pending));
        },
        synth::pipeline_config(), 0.15);
    check(r.in.frames_late_dropped == 1 && all_finite(r), "a frame arriving after the filter passed its time: dropped, counted");
    // IMU stops at 5 s, frames go on: at most max_pending frames wait.
    const Run r2 = run(
        s,
        [&](vio::Pipeline& p) {
            for (const auto& m : s.imu)
                if (m.t < synth::kT0 + 5'000'000'000LL) p.push_imu(m);
            for (const auto& f : s.frames) {
                vio::InputFrame in;
                in.frame = f;
                p.push_frame(in);
            }
            check(p.pending_frames() <= 20, "IMU stopped: waiting frames bounded", static_cast<double>(p.pending_frames()));
            p.close_all();
            check(p.pending_frames() == 0, "close_all: nothing left waiting");
        },
        synth::pipeline_config(), 0.15, 20);
    check(r2.in.frames_overflow > 0 && all_finite(r2), "frames beyond the limit dropped and counted", static_cast<double>(r2.in.frames_overflow));
}

}  // namespace

// Iteration guard (filter.iterated_update.guard: excitation): iterate only where the horizontal
// acceleration in the path frame changes. Constant velocity: never; the weave: once the window is full.
void test_iteration_guard() {
    vio::PipelineConfig c = synth::pipeline_config();
    c.msckf.iterations = 2;
    c.iteration_guard = vio::IterationGuard::EXCITATION;
    const vio::Session cv = synth::make_session(synth::constant_velocity(8), 25);
    const vio::Session wv = synth::make_session(synth::weave(), 25);
    const Run rc = run(cv, [&](vio::Pipeline& p) { synth::push_in_order(p, cv); }, c);
    const Run rw = run(wv, [&](vio::Pipeline& p) { synth::push_in_order(p, wv); }, c);
    size_t early = 0;
    for (const auto& o : rw.out) early += o.k.iterations > 1 && vio::to_sec(o.state.t - synth::kT0) < 10;
    check(rc.st.n_iterated == 0, "guard: constant velocity, no update frame iterated", static_cast<double>(rc.st.n_iterated));
    check(rw.st.n_iterated > rw.st.n_out / 3 && early == 0, "guard: weave iterated once the 10 s window is full, not before",
          static_cast<double>(rw.st.n_iterated));
    vio::PipelineConfig n = c;
    n.iteration_guard = vio::IterationGuard::NONE;
    const Run rn = run(cv, [&](vio::Pipeline& p) { synth::push_in_order(p, cv); }, n);
    check(rn.st.n_iterated == rn.st.n_out, "no guard: every update frame iterated", static_cast<double>(rn.st.n_iterated));
}

int main() {
    test_order();
    test_input_checks();
    test_motion();
    test_degraded_inputs();
    test_live_rules();
    test_iteration_guard();
    return failures == 0 ? 0 : 1;
}
