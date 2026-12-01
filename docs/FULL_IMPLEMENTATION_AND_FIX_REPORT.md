# Full implementation and fix report (project completion phase)

Follows `docs/FULL_VIO_CODE_AUDIT_AND_FIX_REPORT.md` (bugs B1 to B5, suspected problems S1 to S8). This
phase adds the live application, ODOMETRY over UDP, a RECOVERING state, an iteration guard, and fixes
B6 to B12. Everything here was built and run in this container (Ubuntu 24.04, x86_64, g++ 13.3). No
Linux SITL, Gazebo, Pi, camera or flight controller was available: every result is on synthetic or
rendered data, and anything that needs those is marked NOT VERIFIED. Simulator ground truth is used
only to score the estimate and to give the start reference (as before); it is never an input of the
estimator.

Evidence files (logs, benchmark tables, scripts) are in the project files under
`vio-audit/evidence/` (README there); the numbers below are copied from them.

## 1. What changed, in one table

| Area | Before | Now | Default behaviour changed? |
|---|---|---|---|
| Processing core | a lambda inside `vio_replay` | `vio::Pipeline` (`include/vio/pipeline.h`), used by `vio_replay` and `vio_live` | no: bit-identical on 48 benchmark runs, 18 fault replays, the rendered image session, liftoff, recovery on (all columns but `ms_*`) |
| Live operation | none | `vio_live`: one thread per sensor source, bounded queues, a consumer thread that owns the pipeline; session sources (paced) and a TCP stream source ("VS" protocol) | new tool |
| ODOMETRY transport | file only | `--udp [host:]port` in both tools, loopback only unless `--udp-allow-remote`, off unless given | new option, off |
| Frozen camera frames | fused into the MSCKF | not fused while the IMU is not still (`filter.frozen_frames: skip`) | yes, only on frozen frames (B6) |
| Leaving LOST | GOOD after 5 good frames (0.2 s) | through RECOVERING: invalid ODOMETRY until the state shows it converges (`quality.recovering`) | yes, after every LOST (B7) |
| Iterated update | `iterations` on every frame | optional excitation guard (`filter.iterated_update.guard`) | no: iterations stay 1, guard none |
| SITL live bridge | none | `sim/live_bridge.py` (SITL only, passive, forwarding off by default) | new, NOT VERIFIED |

## 2. Task 1: ODOMETRY over UDP

Implementation: `src/udp.cpp`, `include/vio/udp.h`, `src/output.cpp` (`make_odometry`).

- `OdometryPublisher` builds MAVLink 2 ODOMETRY (331): `frame_id` 20 (MAV_FRAME_LOCAL_FRD), `child_frame_id`
  12 (MAV_FRAME_BODY_FRD), `estimator_type` 3 (VIO), component 197 (MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY),
  system id 1 (both settable). Position and attitude covariance from the filter, unchanged; no
  inflation (the owner's decision).
- Validity: LOST, RECOVERING or a non-finite estimate gives quality -1 and NaN position; a velocity
  whose covariance is not finite is sent as NaN. A message whose `time_usec` is not newer than the last
  one is refused and counted (`dropped_not_newer`).
- Transport: a connected UDP socket, non-blocking send. Linux reports ICMP port unreachable as
  ECONNREFUSED on the next send; these are counted (`udp_refused`) and the run continues. A
  destination that is not loopback is refused unless `--udp-allow-remote` is given.
- Modes: offline (`--pace none`, the default of `vio_replay`), real time (`--pace realtime`, the
  default of `vio_live --session`), accelerated (`--pace SPEED`).

Tests (all pass):

| Test | Checks |
|---|---|
| `test_udp_odometry` (20) | loopback send and receive, 50 messages decoded to the values sent; sequence numbers, sysid, compid 197; publisher counts; body velocity R^T v (FRD); time in us and rates = gyro - bias; covariance layout (row-major upper triangle, element 7 is (1,2)); LOST, non-finite estimate and non-finite velocity covariance rules; corrupted frame refused by the CRC; no receiver (open works, sends counted as refused); estimates not newer than the last one not sent; publish after close sends nothing; non-loopback refused without allow_remote; bad address and port refused; lost datagrams counted from the sequence number across the 256 wrap (59) |
| `udp_end_to_end` (python, pymavlink) | `vio_replay --udp` at 8x: 458 of 458 messages arrive, decode with pymavlink and match the CSV row of the same run; wall time matches session time / 8; a run with no receiver completes and counts refused sends; a remote address is refused |
| `test_mavlink_odometry` (5, earlier) | bytes identical to pymavlink |

Real-time measurement (`vio_live --session fig8_1 --pace realtime --camera-latency-ms 30 --udp`,
received by `tools/odometry_listener.py`, file `evidence/live_realtime_fig8_1*.txt`):

| Metric | Value |
|---|---|
| messages sent / received / decoded | 458 / 458 / 458, CSV check ok, no sequence gap |
| ODOMETRY rate | 5.0 Hz (one per update frame: 30 fps camera, `update_stride` 6) |
| largest gap | 0.201 s in message time, 0.220 s in arrival time |
| frame arrival to output latency | median 1.47 ms, p95 2.18 ms, max 21.3 ms (feature tracks, this x86 container) |
| input rates | IMU 200 Hz (18297), frames 30 Hz (2745), baro 20 Hz (1830); no drops, queue high water 1 / 1 / 3 |
| output identical to the offline replay | yes (all columns but `ms_*`) |

A message that arrives says nothing about whether ArduPilot fuses it. That is a SITL EKF3 test
(`docs/LINUX_VALIDATION_HANDOFF.md` part C), NOT VERIFIED.

## 3. Task 2: the live application

Implementation: `src/pipeline.cpp`, `src/live.cpp`, `src/tools/vio_live.cpp`, `tools/stream_session.py`,
`sim/live_bridge.py`.

Ordering rule (the same as the replay, so the output does not depend on arrival interleaving): a frame
at IMU time T = t_frame + td is processed once every IMU sample up to T has been fed, with the first
later sample as "next", once the IMU reaches T + rate_window/2 (for the gyro average), and once the
baro and landed streams reach T (or are closed or stale). An IMU sample is fed only when no frame can
still come before it, the camera is closed, or the camera is stale (`--max-wait`, live only). Frames
that come after the filter passed their time are dropped and counted, never processed out of order.

Input handling, all counted in `InputStats` and printed: repeated, out-of-order and non-finite IMU
samples and frames dropped; frames before the filter starts; frames beyond `--max-pending` (live,
oldest first); unreadable, wrong-size or colour images used as black frames (B8). Queues: per-stream
capacity (IMU 2000, frames 30, other 500) with DROP (count) or BLOCK (back-pressure; the default for
unpaced recordings and for the TCP stream). End markers are never dropped. SIGINT and SIGTERM stop the
sources, drain the queues and process what is pending.

Adapters: recorded session (two threads, IMU link and camera, optional camera latency), TCP stream
(`StreamSource`, the "VS" record protocol in `include/vio/live.h`, used by `tools/stream_session.py`
and `sim/live_bridge.py`), synthetic (`tests/synthetic.h`). A Linux camera / MAVLink adapter for the Pi
is not written (no hardware here; section 9, category E).

Streaming against replay (mandatory comparison):

| Run | Result |
|---|---|
| `vio_live --session`, unpaced and 10x | identical to `vio_replay` (all columns but `ms_*`) |
| `vio_live --session`, rendered image session, real time, 40 ms camera latency | identical; latency median 4.85 ms |
| `stream_session.py` into `vio_live --listen`, feature tracks, unpaced | identical |
| the same with images, unpaced and real time | identical; latency median about 18 ms (images sent as raw pixels over TCP) |
| `fig8_1` real time with UDP (section 2) | identical |

Tests:

| Test | Checks (all pass) |
|---|---|
| `test_pipeline` (29) | order invariance (IMU 0.5 s ahead, camera 0.5 s ahead, random chunks, late baro); repeated, non-finite, out-of-order inputs; unreadable, wrong-size and colour images; constant velocity (error 0.23 m/s, NEES 0.94), weave (0.087, 0.34), weave with rotation (0.15, 0.40), hover (0); every third frame dropped (0.033); irregular arrival 0 to 80 ms; IMU gap flagged; blackout 3 s (LOST, RECOVERING, GOOD, converged 0.019 m/s, nothing valid sent while LOST or RECOVERING); frozen camera 6 s (section 4); td 8 ms estimated 7.78 ms; stalled camera (IMU keeps flowing, pending IMU bounded at 30); late frame dropped; stopped IMU (pending frames bounded); close_all; frame overflow counted; iteration guard (3 checks, section 5) |
| `test_live` (15) | bus DROP counts, BLOCK back-pressure, close wakes a blocked producer, arrival order; two source threads unpaced and paced 20x identical to the replay; decoder: 1-byte chunks, every record type, bad magic / unknown type / wrong length refused, partial record waits, undeclared streams ended; TCP loopback identical; slow consumer with DROP (2231 IMU drops counted, IMU gaps flagged, run completes); stop during a real-time run (all threads end in 20 ms) |
| `live_stream` (python, 4) | `vio_live --session` == replay; TCP stream unpaced == replay; TCP stream at 4x == replay; SIGINT during a real-time run: exit 0 within 2 s, CSV well formed |
| `live_bridge` (python, 10) | `sim/live_bridge.py` message handling with recorded-style messages: stream declaration first, IMU in FC ns (gyro then accel), repeated IMU time dropped, baro from pressure_alt, landed with the latest FC time, attitude reference order, clock offset median then frozen, image before the offset dropped, image stamped sim time minus offset, RGB to grey as `fly_record.py` |

Shutdown edge cases run by hand: `vio_live --listen` with nobody connecting, then SIGINT: exit 0; a
sender that dies mid-stream without an end record: exit 0, the poses so far written.

## 4. Task 3: safe recovery

### B6. Frozen camera frames were fused into the MSCKF (P0, fixed)

A frame whose features did not move at all (a repeated camera buffer) was detected by the monitor
(B5) but still given to the MSCKF. Its zero-motion tracks fit "no rotation, no translation"; accepted
a few at a time they pulled the gyro bias (0.001 to -0.005 rad/s) and the attitude (5 deg error) off,
and the velocity error then grew at about 1 m/s per second at a velocity sigma below 0.9 m/s
(`line_sturn_2`, `frozen:40:10`: 18 m/s error at 61 s). Fix: such a frame (median motion at or below
`quality.frozen_motion_max_px` with at least `quality.frozen_min_features` in common) is not given to
the MSCKF while no zero-velocity update applies; propagation, baro and the monitor go on.
`filter.frozen_frames: fuse` restores the earlier behaviour.

| Fault (8 sessions each) | ATE median before | after |
|---|---|---|
| `frozen:40:5` | 53.9 m | 15.4 m |
| `frozen:40:10` | 79.6 m | 21.0 m |
| `fig8_1`, `frozen:40:10` | 259 m | 3.4 m |
| `line_sturn_2`, `frozen:40:10` | 528 m | 85.5 m (the no-fault run: 78.8 m) |

All 56 replays without a frozen fault are bit-identical, and so are the 48 clean benchmark runs. On
the rendered image session (`frozen:12:4`) 19 update frames were skipped, ATE 0.89 m to 0.83 m.
Tests: `test_pipeline` "frozen camera 6 s" (59 frames skipped; worst velocity error after it 0.060
m/s, against 1.145 m/s when they are fused).

### B7. LOST went back to GOOD 0.2 s later with large velocity errors (P1, fixed)

Before: after LOST, 5 good frames in a row gave GOOD. Over 64 fault replays (8 sessions x 8 fault
sets, `evidence/recovery/`) there were 153 LOST episodes; the first valid output after them had a
velocity error up to 10.1 m/s (3.5 m/s with B6 fixed), and 4413 rows were sent with a valid velocity
and an error above 1 m/s.

Now: LOST goes to RECOVERING after the same 5 good frames. In RECOVERING, ODOMETRY continues with quality -1, NaN
position and linear velocity, and unknown covariances, as in LOST. It returns to LOST at the first failed frame, a velocity sigma
above the DEGRADED limit, or the LOST conditions. It goes to GOOD (DEGRADED while a cap holds) when all
of these hold: at least `min_s` (2 s) in RECOVERING, at least `min_visual_frames` (10) frames with an
accepted visual update or a zero-velocity update, and the velocity sigma at most `max_sigma_growth`
(1.1) times its lowest value in RECOVERING. After a recovery restart (`filter.recovery`) the minimum is
`after_restart_min_s` (4 s) and the monitor is forced to LOST. `quality.recovering.min_s: 0` restores
the earlier behaviour. Nothing here uses ground truth.

Fault replays (8 sessions per row; before / B6 fixed / B6 + RECOVERING):

| Fault | max velocity error at the first valid output after LOST (m/s) | invalid share (LOST + RECOVERING) |
|---|---|---|
| none | 0.73 / 0.73 / 0.50 | 6.0 / 6.0 / 10.3 % |
| blackout 3 s | 0.74 / 0.74 / 0.51 | 8.1 / 8.1 / 21.6 % |
| blackout 10 s | 3.49 / 3.49 / 1.02 | 15.1 / 15.1 / 24.3 % |
| frozen 5 s | 3.38 / 0.73 / 0.44 | 16.1 / 9.3 / 15.0 % |
| frozen 10 s | 10.11 / 0.85 / 1.02 | 21.3 / 13.3 / 22.4 % |
| 100 % outliers 20 px, 5 s | 1.27 / 1.27 / 0.82 | 10.8 / 10.8 / 20.5 % |
| IMU gap 0.5 s | 2.36 / 2.36 / 0.85 | 8.9 / 8.9 / 16.4 % |
| two blackouts of 3 s | 2.80 / 2.80 / 0.54 | 9.3 / 9.3 / 26.9 % |

Totals over the 64 runs: rows sent with a valid velocity and an error above 1 m/s 4413 (before), 1027
(B6), 479 (B6 + B7); largest velocity error within 5 s after a recovery 10.1, 3.85, 1.06 m/s. The cost
is availability: the 3302 rows that RECOVERING withholds had a median velocity error of 0.43 m/s and 33
% of them above 1 m/s, against 1.4 % for the rows still sent, so it withholds mostly bad rows, but not
only. Clean benchmark (48 runs): ATE and NEES unchanged, invalid share up 3 to 5 points on manoeuvring
runs (line_sturn 3.2 to 6.9 %, loop_sturn 4.0 to 7.9 %, line_const 5.0 to 10.3 %), none on fig8 and
approach_hover. With `filter.recovery.enabled` the totals are similar (653 rows above 1 m/s, largest
2.30 m/s within 5 s): recovery restarts stay off by default (owner decision D2, unchanged).

The approach_hover runs show where RECOVERING holds for long: after a blackout in the hover no landmark
is made again and no MSCKF track has geometry, the velocity error grows to 4 m/s, and the old logic
sent it as GOOD. That is limitation S4 (hover without landmarks), now reported instead of hidden.

Tests: `test_quality` `test_recovering` (12 checks): the path GOOD, DEGRADED, LOST, RECOVERING, GOOD;
no valid position or velocity published in RECOVERING; a failed frame back to LOST and a fresh count; sigma above the limit; no
fused track for 12 s holds it (landmark frames count); a growing sigma holds it; 4 s after a restart,
and the flag cleared for the next episode; a restart while GOOD forces LOST; an unusable covariance in
RECOVERING gives LOST; 5 losses in a row each through RECOVERING; `min_s` 0 gives the old behaviour.
Two earlier checks that asserted "GOOD on the 5th good frame after LOST" were changed to the new rule
(they encoded B7). `test_pipeline` blackout check (LOST, then RECOVERING, nothing valid sent).

## 5. Task 4: iteration guard

`filter.iterated_update.guard: excitation`: on an update frame the configured iterations are used
only if the horizontal acceleration in the path frame (along and across track, from the estimated
attitude and the IMU, no ground truth) varied by at least `min_accel_change_m_s2` over
`quality.excitation.window_s` (10 s) above `min_speed_m_s` (3 m/s); otherwise 1 iteration. Reason
(audit section 13.1): iterations help when the acceleration changes (scale observable) and hide drift
on constant-speed legs.

Benchmark, 8 scenarios, median over seeds (ATE % of distance / position NEES, honest value 3; GOOD
share where it matters). Files `evidence/bench/`.

| Scenario | baseline (1 iteration) | 2 iterations, no guard | guard 1.0 | guard 0.5 |
|---|---|---|---|---|
| seeds 1-6 | | | | |
| fig8 | 0.194 / 4.68 | 0.126 / 3.80 | 0.121 / 3.77 | 0.120 / 3.73 |
| line_const | 12.9 / 53.6 (GOOD 0.13) | 14.3 / **142** (GOOD **0.50**) | 12.9 / 53.6 | 9.31 / 29.3 (GOOD 0.16) |
| line_sturn | 1.51 / 13.1 | 0.392 / 1.63 | 0.833 / 4.86 | 0.397 / 1.61 |
| line_speed | 6.31 / 55.0 | 0.479 / 2.56 | 6.30 / 54.8 | 1.20 / 3.64 |
| loop_const | 4.91 / 33.2 | 6.02 / **115** (GOOD **0.56**) | 4.91 / 33.2 | 2.96 / 14.9 |
| loop_sturn | 0.488 / 3.59 | 0.593 / 6.00 | 0.436 / 3.09 | 0.589 / 5.84 |
| approach_hover | 0.226 / 1.54 | 0.202 / 1.54 | 0.226 / 1.54 | 0.226 / 1.54 |
| hover | 148 / 11.1 | 210 / 18.7 | 148 / 11.1 | 165 / 11.1 |
| held-out seeds 7-9 | | | | |
| fig8 | 0.279 / 4.31 | 0.147 / 2.08 | | 0.143 / 1.99 |
| line_const | 12.7 / 49.2 (GOOD 0.12) | 15.4 / **172** (GOOD **0.54**) | | 7.89 / 23.6 (GOOD 0.12) |
| line_sturn | 1.03 / 6.64 | 0.61 / 3.49 | | 0.601 / 3.39 |
| line_speed | 6.26 / 55.4 | 0.679 / 3.23 | | 1.28 / 4.44 |
| loop_const | 4.18 / 31.2 | 5.70 / **105** | | 2.66 / 14.5 |
| loop_sturn | 0.537 / 4.06 | 0.39 / 4.29 | | 0.414 / 4.23 |
| approach_hover | 0.263 / 3.50 | 0.249 / 3.13 | | 0.263 / 3.50 |
| hover | 255 / 20.4 | 251 / 7.72 | | 243 / 17.2 |

Reading: without the guard, 2 iterations raise the GOOD share on constant-speed legs from 0.13 to 0.50
while the position NEES rises from 54 to 142: the gain in RMSE elsewhere comes with misleading
uncertainty there, so it is not accepted. Guard 1.0 blocks that but also loses the real line_speed
gain. Guard 0.5 (chosen on seeds 1-6, checked on seeds 7-9) improves ATE and NEES in every moving
scenario on the held-out seeds; on seeds 1-6 loop_sturn got worse (0.488 to 0.589, NEES 3.59 to 5.84)
and hover differs (hover is broken either way, S4).

Decision: the default stays `iterations: 1`, `guard: none` (no default output change). The code
default of `min_accel_change_m_s2` is 0.5. Recommended candidate for SITL: `iterations: 2`,
`guard: excitation`, `min_accel_change_m_s2: 0.5`. Synthetic evidence only; the threshold was tuned on
the same generator. Tests: `test_pipeline` guard checks (constant velocity: 0 frames iterated; weave:
148 of 251 iterated, none before the 10 s window is full; no guard: all 251).

## 6. Task 5: other defects found and checks run

- ASan + UBSan build (`-fsanitize=address,undefined`, leaks on): all 16 CTest suites, fault replays
  (frozen, blackout, IMU gap with outliers and a recovery restart) and the rendered image session: no
  finding. Two timing checks fail under ASan only because the build is slower than 20x / 8x real time
  (paced live test, UDP pacing check). The paced live test now uses BLOCK so its output does not depend
  on the machine's speed; overflow is tested separately with DROP.
- ThreadSanitizer: `test_live` and `vio_live --session --pace 5 --udp`: no data race reported.
- `-Wall -Wextra -Wshadow -Wconversion`: only count-to-double conversions in printouts.
- B8 to B12 below.

## 7. Task 6: defect list with tests

Earlier phase: B1 to B5 (audit report section 3). This phase:

| # | Defect | Severity | Found by | Fix | Test |
|---|---|---|---|---|---|
| B6 | frozen camera frames fused into the MSCKF, attitude and gyro bias pulled off | P0 | fault replays (section 4) | not fused while not still; `filter.frozen_frames` | `test_pipeline` frozen camera (2 checks); 64 fault replays |
| B7 | LOST back to GOOD after 0.2 s with up to 3.5 m/s velocity error | P1 | fault replays | RECOVERING state | `test_quality` `test_recovering` (12); `test_pipeline` blackout |
| B8 | an unreadable or wrong-size image reached the tracker and crashed it (OpenCV assert on an empty image) | P1 | live stream with images | used as a black frame, counted (`frames_bad_image`) | `test_pipeline` unreadable / wrong-size / colour images |
| B9 | live stream input waited forever for baro and landed streams the sender does not have (frames overflowed) | P2 | `vio_live --listen` with feature tracks | stream declaration record (type 8); undeclared streams are ended | `test_live` decoder "undeclared streams ended"; `live_stream` |
| B10 | live stream output differed from the replay: start reference without biases, quaternion not normalized | P2 | stream against replay comparison | 136-byte reference with biases, normalized, a bad quaternion dropped | `test_live` decoder reference exact; `live_stream` (3 identity checks) |
| B11 | `odometry_listener.py --csv` crashed with a traceback when the run wrote no CSV | P3 | real-time run | reports FAIL with the reason | run by hand (section 6) |
| B12 | `vio_live` printed a latency of -1 ms when there was no output | P3 | shutdown edge case | prints NOT MEASURED | run by hand |
| T1 | paced live test depended on the machine being faster than 20x real time | test defect | ASan run | BLOCK for the identity check | `test_live` |

Problems written down and not fixed (with the decision they need) are in `docs/REMAINING_BLOCKERS.md`.

## 8. Required metrics

All on synthetic data in this container. "NOT MEASURED" means it could not be measured here.

| Metric | Value | Where |
|---|---|---|
| ATE | section 5 table (baseline column = the defaults; RECOVERING and frozen skip do not change it on clean data) | `evidence/bench/recov.txt` |
| RPE | NOT MEASURED in this phase (the benchmark script reports ATE, max velocity error, NEES); `tools/metrics.py` computes it per run | |
| max position error | per fault run in `evidence/recovery/*.txt` (ATE column); not tabulated for the clean runs | |
| velocity error | max velocity error per scenario in `evidence/bench/*.txt` (vmax column) | |
| NEES | position NEES section 5; velocity NEES in the bench JSON | |
| quality classes | GOOD / DEGRADED / LOST / RECOVERING shares per scenario in `evidence/bench/recov.txt`; fault runs section 4 | |
| latency | section 2 (features, 1.47 ms median) and section 3 (images over TCP, about 18 ms median); Pi latency NOT MEASURED | |
| input rates | section 2 | |
| ODOMETRY frequency and gaps | 5.0 Hz, largest gap 0.201 s (message time), 0.220 s (arrival) | section 2 |
| reset counts | `reset_counter` is always 0 (no state reset exists; see blockers); recovery restarts 0 by default | |
| recovery | section 4 | |
| anything on SITL, Gazebo, Pi, real FC | NOT MEASURED | `docs/LINUX_VALIDATION_HANDOFF.md` |

## 9. Gap classification

Categories used here (defined for this report):
A implemented and verified in this environment; B implemented, verified here only on synthetic or
offline data, needs the Linux SITL run; C implemented, NOT VERIFIED (cannot run here); D not
implemented, needs an owner or team decision first; E not implemented, needs hardware or another
environment.

| Item | Category |
|---|---|
| Pipeline core, input checks, ordering rule | A |
| `vio_live` with session and TCP stream sources, queues, shutdown | A |
| ODOMETRY encoding, UDP loopback transport, pacing | A |
| Frozen-frame skip (B6), RECOVERING (B7), B8 to B12 | A (synthetic and rendered data) |
| Iteration guard | B (benchmark synthetic only; candidate setting for SITL) |
| VIO accuracy and monitor thresholds on Gazebo images | B |
| `sim/live_bridge.py` (SITL + Gazebo into `vio_live`) | C |
| ODOMETRY arriving in SITL and EKF3 fusing it | C, and D (EKF3 ExtNav configuration is a team decision) |
| camera / accel timing in the SITL stream (`fc_filtered`) | C (measurement script in the handoff) |
| `reset_counter` policy after RECOVERING, noise inflation, enabling `filter.imu_gap_noise`, recovery restarts, iterations default | D |
| Straight-leg scale drift (S1, S2), hover without landmarks (S4), td reliability (S3) | D (estimator design work; detected and reported, not solved) |
| Pi camera and MAVLink adapters, real calibration, timing on the Pi, real flights | E |
