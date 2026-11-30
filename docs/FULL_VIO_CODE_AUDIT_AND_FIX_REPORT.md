# Full VIO code audit and fix report

Date 2026-11-29. Audit of `mor1artea/uav-vio-navigation` at `fd39b04`, with fixes on branch
`claude/project-thread-4p48go`. Everything here was run in a Linux container (x86, no GPU, no
Gazebo, no SITL). Nothing was run on Solia's Linux machine, on the Pi or on the flight controller.
Items that need that evidence are marked **NOT VERIFIED**; `docs/LINUX_END_TO_END_VALIDATION_CHECKLIST.md`
says how to get it.

Verdict: **PARTIALLY READY - REMAINING BLOCKERS** (section 12).

## 1. Repository baseline

| Item | State |
|---|---|
| `main` | `fd39b04` "filter: landmark age limit 600 s; long hover docs", no local changes at the start |
| `fix/sim-bringup-fd39b04` (Solia) | `fd39b04` + `d8bbf59` (launcher path resolution) + `6491f51` (stop SITL before Gazebo). Both commits exist on GitHub and change only `sim/run_sim.sh`. Not touched by this work |
| This work | branch `claude/project-thread-4p48go` from `fd39b04`. It does not touch `sim/`, so it merges with Solia's branch without conflict (`git merge-tree` checked) |
| Build environment | Ubuntu 24.04.5 container, g++ 13.3, CMake 3.28, Eigen 3.4.0, OpenCV 4.6.0, yaml-cpp 0.8.0, Python 3.13, numpy 2.5 |

Solia's two commits were read and look right: `REPO` and `WORLD` are resolved before the `cd` into
the SITL folder, a relative `SIM_DIR` is made absolute, and shutdown now stops SITL first (it needs one
more JSON packet from Gazebo to leave its loop) and keeps a non-zero exit status. They were not run
here (no Gazebo).

## 2. Architecture: implemented, tested, documented only, missing

| Stage | State | Tested by |
|---|---|---|
| Session reader (EuRoC layout: IMU, camera, ground truth, baro, landed flag) | implemented | `test_robustness` (new), all replays |
| Feature tracker: KLT, gyro prediction, forward-backward check, sky mask | implemented | `test_frontend`, rendered sessions |
| Camera models (radtan, equidistant) and rolling-shutter correction | implemented | `test_camera_models` |
| IMU propagation (midpoint, accel delay shift) | implemented | `test_imu_propagation`, `test_filter` |
| Right-invariant error-state EKF, clones, landmarks, moving origin | implemented | `test_filter` (numeric Jacobians, origin shift) |
| MSCKF update (nullspace projection, per-track and joint chi2 gate, QR compression) | implemented | `test_filter`, replays |
| Online camera-IMU time offset td | implemented, weak (section 7) | `test_filter` (td Jacobian) |
| Baro update, zero-velocity updates | implemented | `test_filter` |
| Quality monitor GOOD / DEGRADED / LOST and what would be sent | implemented, **logged only** | `test_quality` |
| Fault injection | implemented | `test_inject` |
| Synthetic generator, renderer, metrics, NEES, repeated runs | implemented | `tools/test_metrics.py` |
| `sim/`: SITL + Gazebo open-loop recording, converter to sessions, replay script | implemented, run by Solia (reported) | `sim/test_make_session.py` |
| Camera capture on the Pi | **missing** | |
| Live VIO process (anything that is not an offline replay) | **missing** | |
| MAVLink output: ODOMETRY (331) packed as ARDUPILOT_SETUP.md sections 3 and 5 say, written to a file by `vio_replay --odometry-out` (section 13) | implemented, **offline only** (no serial or UDP sender) | `test_mavlink_odometry` (byte-identical to pymavlink), `tools/check_odometry.py` |
| MAVLink input (HIGHRES_IMU, landed state) and a live sender | **missing**; only `config/vio.yaml` keys and `docs/ARDUPILOT_SETUP.md` | |
| Pi recorder, recording converter, real calibration | **missing** (specs in RECORDING.md, CALIBRATION.md) | |
| Closed loop in SITL (our output into EKF3) | **missing** (needs the MAVLink output) | |

Data flow that exists today, all offline: session on disk -> `vio_replay` (tracker on images or
features from a file) -> IMU propagation -> clone -> MSCKF / landmark / baro / zero-velocity updates ->
quality monitor -> CSV -> `tools/metrics.py`, `tools/consistency.py`. The arrow "navigation output ->
MAVLink -> ArduPilot" does not exist in code.

## 3. Confirmed bugs (fixed)

Every fix has a regression test that fails on `fd39b04` and passes now.

### B1. A NaN measurement passes the chi2 gate and corrupts the state for good (P0)

- Files: `src/filter.cpp` `Filter::update`; `src/msckf.cpp` `update_landmarks`, `init_landmark`,
  `stacked_update`.
- Reproduction: `test_robustness` "NaN residual, gated update". On `fd39b04` the update with a NaN
  residual is applied (returns true) and the state and covariance become NaN. Ungated updates (landmark
  and landed updates) had no check at all.
- Root cause: the gate was `if (chi2 > limit) reject`; with chi2 = NaN the comparison is false, so the
  update went through. Nothing checked the residual, the Jacobian, the LDLT or the correction.
- Fix: `update()` refuses non-finite r, H, R, a failed LDLT and a non-finite correction; every chi2 test
  is written `!(chi2 <= limit)` so NaN fails it (the quality monitor already used this style).
- Result: 3 new checks pass. On all 48 benchmark runs the estimator output is bit-identical to
  `fd39b04` (the fix changes nothing when the data are finite).

### B2. A camera frame with a repeated or older time stamp is counted twice (P1)

- Files: `src/msckf.cpp` `Msckf::process`, `include/vio/msckf.h`.
- Reproduction: `test_robustness` "repeated or older camera frame". On `fd39b04` the same frame given
  twice adds a second clone with the same key; `linearize()` then matches every observation of that
  frame to both clones, so the same pixel enters the update twice (overconfident update), and a clone
  slot of the window is wasted.
- Fix: `process()` ignores a frame that is not after the previous one (`MsckfStats::frame_ignored`).
  This matters for the live system (repeated camera buffers, clock steps), where no loader filters the
  frames first.

### B3. The session reader accepts NaN / inf values and repeated camera time stamps (P1)

- File: `src/session.cpp` `read_csv`, `load_session`.
- Reproduction: `test_robustness` "IMU sample with NaN refused", "feature pixel inf refused", "image
  list with a repeated time stamp refused". On `fd39b04` all three load (`std::stod` reads "nan" and
  "inf"; the sort check allows equal time stamps).
- Fix: non-numbers and non-finite numbers are refused with file and line; repeated camera time stamps
  are refused (the same error class as the existing "not sorted" check).

### B4. The quality monitor reported GOOD while the velocity error grew without bound on straight legs and constant turns (P1)

- Files: `src/quality.cpp`, `include/vio/quality.h` (new cap `CAP_VEL_UNOBSERVED` = 4),
  `config/vio.yaml` `quality.velocity_observed`.
- Reproduction (`fd39b04`, 6 seeds per row, see section 5): on the 5 km straight leg at constant speed
  77.5 % of the rows with more than 1 m/s velocity error were GOOD, on the constant-speed loop 83 %.
- Root cause: the monitor looks at the size of the velocity sigma (0.9 m/s for DEGRADED). On these legs
  nothing measures the speed (no change of acceleration, so no scale), the error grows to 6 m/s while
  the sigma grows only with the accelerometer noise, to 0.7 m/s. The size never crosses the limit; the
  growth is the signal.
- Fix: DEGRADED (a cap, not a failed frame, so it never causes LOST by itself) when the velocity
  variance in its worst direction grew over the last 60 s at more than 0.2 times
  `accel_noise_density^2` per second, which is what an unobserved velocity does. An observed velocity
  keeps a bounded variance. Off while the drone is still. New column `q_var_growth`.
- Regression test: `test_quality` "velocity variance growing like dead reckoning for 60 s: DEGRADED",
  plus a bounded case (no cap in 300 s) and the reset by a still period.
- Result: rows with more than 1 m/s error that are GOOD: straight constant speed 77.5 % -> 1.0 %, loop
  constant speed 83.3 % -> 0.7 %, straight with speed changes 77.7 % -> 38.2 %. Cost on healthy
  flights: GOOD share figure eight 94.5 % -> 91.3 %, S-turn leg 81.9 % -> 74.9 %, S-turn loop 80.5 % ->
  75.0 %, approach and hover unchanged 95.5 %. The cap does not stop the FC from fusing (DEGRADED is
  fused with a lower score); whether DEGRADED for this reason should also send a NaN velocity is the
  owner's decision. The 60 s / 0.2 values are placeholders like the other quality limits.

### B5. Frozen images and a filter locked out of its images were not detected; the divergence was reported as DEGRADED for 25 s (P0)

- Files: `src/quality.cpp`, `include/vio/quality.h` (new frame checks `FAIL_FROZEN` = 512 and
  `FAIL_VISUAL_REJECTED` = 1024), `src/msckf.cpp` (`MsckfStats::landmark_used`),
  `src/tools/vio_replay.cpp`, `config/vio.yaml`.
- Reproduction: figure eight seed 1 with `--inject frozen:40:5`. During the freeze a few frozen tracks
  pass the gate and tilt the state; after it every real track is rejected (0 used, 5-15 rejected per
  update, fewer than the 10 the inlier check needs), the filter runs on the IMU alone and the velocity
  error grows to 20 m/s, position error 355 m at the end. On `fd39b04` the monitor showed GOOD at 44.4-
  45.6 s (1.5-2 m/s error) and DEGRADED from 45.8 s to about 70 s (error up to 13 m/s), LOST only when
  the sigma passed 2 m/s. This is HANDOFF section 3 "With fewer than 10 tracks per update the inlier
  check is skipped, so frozen images and outliers are not seen there", and the trigger of HANDOFF
  section 2 item 2.
- Fix (the "report LOST" baseline D3 of the step 4 plan, no recovery): a frame fails when the features
  did not move at all since the last update frame (median motion at most 0.001 px with at least 10
  features in common: a repeated buffer; a live image always has sub-pixel noise), or when no MSCKF
  track and no landmark has been accepted for 1 s while at least 10 tracks were tested and rejected.
  Two seconds of failed frames give LOST as before.
- Regression tests: `test_quality` "frozen image", "0.05 px motion (hover): not frozen", "every track
  rejected: failed after 1 s, LOST about 2 s later", "one accepted update ends the lock-out".
- Result: the frozen run is LOST from 41 s on and every row with more than 1 m/s error is not GOOD
  (was mostly DEGRADED or GOOD). False alarms on the 48 fault-free benchmark runs: none (GOOD and LOST
  shares identical before and after these two checks). Recovery (D2: restart velocity, biases, td) is
  not built: it changes the estimator and is the owner's decision. The estimate itself still diverges
  after a 5 s freeze; it is now reported as LOST.

## 4. Suspected problems and limits (not fixed, with evidence)

| # | Problem | Evidence | Status |
|---|---|---|---|
| S1 | Scale / speed drift on straight legs and constant turns | 12.9 % ATE (11-17.2), 6.1 m/s velocity error; none with noise-free data (0.07 %); pixel noise alone or IMU noise alone each cause it | estimator limitation, not a coding error found (section 5). Detected now (B4) |
| S2 | Overconfident covariance on those legs | position NEES 53.6 (40-85.5), velocity NEES 29.7 | not fixed: needs either a better linearization (midpoint, iterated update) or noise inflation, both owner decisions |
| S3 | Online td is overconfident and unreliable | section 7 | not fixed; recommendation below |
| S4 | Hover from an in-flight start without landmarks | `--scenario hover`: no landmark is ever made (wobbles give less than the 3 deg landmark parallax), 0.7 MSCKF tracks per update, velocity error up to 5.8 m/s; monitor DEGRADED or LOST 93 % of the time | known (HANDOFF), monitor reports it |
| S5 | IMU gaps: covariance overconfident with the gap-noise switch off | `--inject imu_gap:40:0.5`, 6 runs: velocity NEES 10-38 in the 10 s after the gap (off), 1.5-4.7 (on); hover velocity error 2.45 -> 0.31 m/s, 2.81 -> 0.34 m/s | strong evidence for enabling `filter.imu_gap_noise` (HANDOFF item 1, owner review) |
| S6 | Monitor misses moderate errors after short blackouts on S-turn legs | 3 rows above 1 m/s still GOOD after `blackout:40:3` on `line_sturn_1` (vmax 1.05 m/s) | marginal, left |
| S7 | Duplicate IMU time stamps | counted twice by the still detector and the zero-velocity gyro mean (harmless size); propagation skips them | not changed |
| S8 | EuRoC NEES 60-70, 33-38 % chi2 rejections | could not be re-run: the EuRoC download host is blocked by this container's network policy | NOT VERIFIED here |

Checked and found correct (numerically or by derivation): right-invariant error dynamics and noise
input matrix, the clone td Jacobian, the pixel Jacobians, the landmark coupling to the IMU attitude
error, the priors' conversion to invariant errors, the origin shift, the baro Jacobian, the
zero-velocity update, the QR compression, the static start covariance. Covariance positive
semidefinite on all 69 660 output rows of the benchmark. Quaternions normalized after every step.

## 5. VIO accuracy (synthetic, 6 seeds, median and range)

Settings: `config/vio.yaml` + `config/replay_synthetic.yaml`; sessions from `tools/gen_synthetic.py`
with the options in the table; driver script `bench.py` (kept outside the repo, commands in section 10).
Estimator output before and after this work is bit-identical, so one accuracy table covers both.

| Scenario (generator options) | ATE % | max vel err m/s | pos NEES (3) | vel NEES (3) |
|---|---|---|---|---|
| figure8 `--scenario figure8 --baro` | 0.194 (0.143-0.292) | 0.43 (0.38-0.70) | 4.68 (2.99-6.48) | 3.61 |
| straight 5 km const `--scenario line --duration 420 --speed 12 --height 40 --density 0.004 --baro` | 12.9 (11-17.2) | 6.1 (4.2-8.3) | 53.6 (40-85.5) | 29.7 |
| straight + S-turns (`--manoeuvre sturn`) | 1.51 (0.57-1.85) | 0.88 (0.60-1.06) | 13.1 (4.4-19.6) | 3.52 |
| straight + speed changes (`--manoeuvre speed`) | 6.31 (5.27-6.83) | 2.8 (2.6-3.1) | 55 (39-66) | 18.6 |
| loop 5 km const (`--scenario loop`) | 4.91 (3.61-6.5) | 5.4 (4.1-7.3) | 33.2 (22-53) | 23.6 |
| loop + S-turns | 0.49 (0.27-0.78) | 0.75 (0.67-0.95) | 3.59 (1.1-8.3) | 3.03 |
| approach + hover `--scenario approach_hover --baro` | 0.23 (0.16-0.32) | 0.21 (0.18-0.28) | 1.54 (1.1-2.2) | 3.04 |
| hover from start `--scenario hover --baro` | (tiny distance) | 5.8 (1.4-15.1) | 11.1 (8.8-24) | 9.2 |

These reproduce the team's numbers: figure eight 0.15-0.2 %, straight leg with lateral motion about
1 %, straight leg at constant speed about 13 %.

Straight-leg drift, what was measured (seed 1, 5 km):

| Generator noise | velocity error at 420 s | sigma_v |
|---|---|---|
| all noise (default) | 7.8 m/s | 0.70 |
| `--no-noise` | 0.04 m/s | 0.72 |
| pixel noise 0, IMU noise and biases | 3.1 m/s | 0.63 |
| pixel noise, no IMU white noise | 5.6 m/s | 0.65 |
| no pixel noise, no IMU noise, no biases | 0.04 m/s | 0.70 |

So the drift is not a systematic coding error (perfect data give perfect speed). With noise the
linearized update pushes the speed in one direction every update (about 4 mm/s per update), in a
direction that nothing observes without changes of acceleration, so the push accumulates. The sigma
grows exactly like dead reckoning (0.04 m/s per sqrt(s)), which is why the growth detector of B4 works.
Speed changes along the track help less than turns (6.3 % against 1.5 %). Midpoint linearization (off)
reduces it on synthetic data (DATASETS.md section 7); not re-evaluated here.

Rendered images with the tracker running inside the replay: see section 10.

Performance (this container, Intel Xeon, one thread, `vio_replay` on feature sessions; not the Pi,
not representative of the deployment): filter 0.53-0.73 ms per update frame plus 0.42-1.09 ms for the
visual update; whole 420 s session replays in 2.1 s, peak memory 75-115 MB. Tracker time on images:
section 10. Pi 5 CPU time: NOT VERIFIED (point A of HANDOFF).

## 6. Covariance and quality monitoring

- Consistent: figure eight, S-turn loop, approach and hover (position NEES 1.5-4.7 for 3 dof).
- Overconfident: constant-speed straight leg and loop (NEES 33-54), speed changes without turns
  (NEES 55), after IMU gaps with the gap noise off (velocity NEES 10-38), td (section 7). In all of them
  the overconfidence is in a direction the motion does not excite.
- The monitor before this work: sigma size, frame checks and two caps. It did not see S1 (B4), frozen
  images or a filter that rejects every track (B5), and passed NaN measurements into the state (B1).
- After: S1 is DEGRADED within 60 s of the start of a constant leg (on these sets the error passes 1 m/s
  only after about 108 s); frozen images and visual lock-out give LOST in about 3 s.
- Still not detected: a slowly wrong velocity while turns keep the variance bounded (S-turn legs reach
  0.9-1.1 m/s error and stay GOOD); overconfidence itself (no way to see it without ground truth
  online). The monitor stays passive: it changes nothing in the estimate, and nothing sends it yet.

Fault injection after the fixes (`--inject`, figure eight seed 1, states every 0.6 s from 39.5 s):

| Fault | Monitor | max vel err | final pos err |
|---|---|---|---|
| blackout 3 s | DEGRADED, LOST, back to GOOD | 0.51 | 0.7 m |
| blackout 10 s | LOST for the blackout, GOOD after | 1.33 | 1.5 m |
| frozen 5 s | LOST from about 41 s (was GOOD / DEGRADED, B5) | 20.4 | 355 m (diverges, no recovery) |
| 30 % outliers of 20 px, 5 s | DEGRADED | 0.50 | 0.8 m |
| 100 % outliers, 5 s | DEGRADED then LOST | 0.66 | 0.9 m |
| IMU gap 0.5 s | DEGRADED 2 s | 0.40 | 1.1 m |
| td step +20 ms | stays GOOD | 0.43 | 1.3 m |

## 7. Timing and calibration

Measured with `gen_synthetic.py --td` (camera stamps written td earlier), td prior sigma 5 ms
(`replay_synthetic.yaml`), figure eight, seeds 1-4, true td 0, +10, -10 ms:

| `imu.td_rate_window_ms` | abs td error at the end, median (max) | td sigma at the end | td NEES over the run (honest 1) |
|---|---|---|---|
| 30 (default) | 7.6 ms (15.0) | 1.47 ms | 16.0 |
| 100 | 7.2 ms (15.7) | 2.33 ms | 8.2 |
| 200 | 5.9 ms (16.5) | 2.91 ms | 3.8 |

- With noise-free data td stays at its prior (sigma 5 -> 4.8 ms) and does not move towards the truth:
  on these trajectories td is barely observable (a td error is a common shift of the clone window along
  a nearly constant velocity and rotation rate, which looks like the unobservable position and yaw).
- With noise the sigma drops to 1.5 ms: removing only the gyro white noise from the generator keeps it at
  4.6 ms. The gyro noise in the averaged rate of the td Jacobian makes the clones look as if they rotated
  differently, so the filter believes it learns td. That information is false; the estimate wanders
  (truth 0 ended at 10.6 ms with sigma 1.5 ms).
- Impact on navigation is small on these trajectories: truth 10 ms, ATE 0.138-0.250 % online, 0.145-
  0.243 % with td fixed at 0, 0.128-0.232 % fixed at the truth. A fast-rotating real drone is more
  sensitive (rotation rate x td error).
- Accel against gyro delay: `shift_accel` was read and is correct for either sign; it acts only on
  sessions marked `fc_filtered: true`. Not re-validated beyond the existing tests.
- Recommendation (owner decision): take td from calibration (CALIBRATION.md step 3, Kalibr or the gyro
  cross-correlation) and either fix it (`imu.td_estimate_online: false`) or keep it online but do not
  trust its sigma; a longer rate window (100-200 ms) halves the overconfidence but does not remove it.
- Needed from real data: camera exposure time stamps and their clock (Pi monotonic or sensor), the FC
  `HIGHRES_IMU.time_usec` mapping to the Pi clock (TIMESYNC), the frame interval jitter, and a 60 s
  bench recording rotating the drone by hand about all axes for the cross-correlation.
- Solia's question about accelerometer time alignment in the simulation: NOT VERIFIED. SITL's
  `INS_ACCEL_FILTER` 20 Hz and `INS_GYRO_FILTER` 80 Hz give different delays; `sim/README.md` says the
  delay difference of `config/vio.yaml` is not applied to SITL sessions. A cross-correlation of the
  recorded accel and gyro against the ground-truth motion (checklist step 7) answers it.

## 8. Simulation integration

| Level | State |
|---|---|
| 1 Build and unit tests | verified here: 8/8 CTest (7 original + `robustness`), `sim/test_make_session.py` ok |
| 2 Simulation infrastructure (Gazebo, SITL, GPU, sensors) | reported by Solia on her machine; **NOT VERIFIED** here (no Gazebo, no GPU) |
| 3 VIO on simulated camera and IMU | only offline: `fly_record.py` records, `make_session.py` converts, `vio_replay` replays. No live consumer exists. No sim replay results were available to this audit: **NOT VERIFIED** |
| 4 Flight controller integration | **not implemented** (no MAVLink output) |
| 5 End-to-end GNSS-denied navigation | **not possible yet** |

The open-loop flights fly the drone on the autopilot's own estimate (simulated GPS with the repo's
defaults); the recording contains no GPS and the VIO never steers. So a good sim replay result is a
Level 3 result about the estimator on Gazebo images, nothing more.

## 9. ArduPilot EKF configuration

Read in the Copter-4.6.3 source (`libraries/AP_AHRS/AP_AHRS.cpp`, `AP_AHRS.h`, `AP_AHRS_SIM.cpp`):

- `AHRS_EKF_TYPE` defaults to 3 (EKF3); `Tools/autotest/default_params/copter.parm` and
  `sim/vio-iris.parm` do not set it, and `run_sim.sh` wipes the parameters (`-w`). With the repo's
  scripts SITL should therefore run EKF3 on the simulated GPS.
- Value 10 is `EKFType::SIM` (not in the documented value list): the attitude, velocity and position
  come straight from the simulator's truth.
- `AP_AHRS_SIM::send_ekf_status_report` sends a fixed report "with everything looking good": flags
  ATTITUDE 1 + VELOCITY_HORIZ 2 + VELOCITY_VERT 4 + POS_HORIZ_REL 8 + POS_HORIZ_ABS 16 + POS_VERT_ABS 32 +
  POS_VERT_AGL 64 + PRED_POS_HORIZ_REL 256 + PRED_POS_HORIZ_ABS 512 = **895**, all variances 0. That is
  exactly what Solia saw, so those values say nothing about any estimator.
- Where 10 came from in Solia's run is **NOT VERIFIED** (her Docker image or a parameter file outside
  this repo). Not changed here.
- What it means for the phases: for open-loop recording either SIM or EKF3-on-GPS works (the VIO is
  judged offline against ground truth). EKF3 validation with our ODOMETRY needs the MAVLink output that
  does not exist, `AHRS_EKF_TYPE=3`, `EK3_SRC1_POSXY/VELXY = 6` (ExternalNav), GPS disabled for the
  GNSS-denied part, and a separately approved test configuration. Decision needed (section 12).
- DataFlash: `LOG_BACKEND_TYPE=1` (file) with `LOG_DISARMED=0` logs only while armed, so a disarmed
  run writes no BIN by design. For a disarmed diagnostic log in SITL only: set `LOG_DISARMED=1` on the
  running SITL, read it back, run, set it back to 0 and read back again (checklist step 10). Since
  `run_sim.sh` starts with `-w`, nothing persists to the next start. Never on the real FC (repo rule).

## 10. Test results

Commands (from the repository root):

```
cmake -S . -B build -G Ninja && cmake --build build && ctest --test-dir build
python3 sim/test_make_session.py
```

| Test | `fd39b04` | this branch |
|---|---|---|
| imu_propagation, camera_models, frontend, filter, inject, metrics | pass | pass |
| quality (old checks + 7 new) | pass | pass (the new checks use signals and caps that do not exist on `fd39b04`; the fault replays of B4 and B5 are their reproduction) |
| robustness (new, 8 checks) | 7 of 8 fail when built against the `fd39b04` sources (all but "valid session loads") | pass |
| mavlink_odometry (new, 5 checks: checksum, frame identical to pymavlink 2.4, NaN when invalid, body velocity covariance against a numerical Jacobian) | does not exist | pass |
| iterated_recovery (new, 10 checks: iterated update finite, consistent and converging; restart covariance structure) | does not exist | pass |
| `sim/test_make_session.py` | ok | ok (unchanged) |
| Build warnings with `-Wall -Wextra` | none | none |

Experiments (synthetic, 6 seeds per scenario): `bench.py --out <dir>` generates the 8 scenarios of
section 5 with `tools/gen_synthetic.py <dir> --seed N <options>` and replays each with
`build/vio_replay <session> --mode vio --config config/vio.yaml --config config/replay_synthetic.yaml`.
Faults: the same with `--inject blackout:40:3` etc. td: `--td 10` etc. with
`--config <file setting imu.td_rate_window_ms>`. Skipped: EuRoC MH_01_easy (download blocked here),
anything with Gazebo or SITL, the Pi.

Rendered images (tracker inside the replay, 30 s figure eight at 25 m, `tools/render_ground.py`):
see the addendum at the end of this file.

## 11. Linux handoff

See `docs/LINUX_END_TO_END_VALIDATION_CHECKLIST.md`. It uses Solia's existing environment, starts
disarmed, collects machine-readable evidence, and says for each artifact why it is needed.

## 12. Remaining blockers

| Item | State |
|---|---|
| NaN into the state through the gate (B1) | fixed, tested |
| Repeated frames counted twice (B2), loader accepting NaN / repeats (B3) | fixed, tested |
| Monitor misses straight-leg / constant-turn drift (B4) | fixed (detected), estimator drift itself remains |
| Frozen image and visual lock-out not detected (B5) | detected (LOST); recovery built behind `filter.recovery.enabled` (off), mixed results (section 13), owner decision D2 |
| Overconfident covariance on unexcited legs (S2) | open, owner decision. The iterated update was built and measured (section 13): it does not fix S2 and hides it from the monitor |
| td online estimate overconfident (S3) | open, recommendation in section 7 |
| IMU gap noise switch (S5) | evidence says turn it on; owner decision |
| Live module, camera capture, MAVLink input, live ODOMETRY sender | not implemented: blocks Levels 4-5. The ODOMETRY packing exists and is checked offline (section 13) |
| Which estimator SITL should run (SIM type 10 vs EKF3) | **architecture decision needed** |
| Sim replay results on Gazebo data, real sensor timing | NOT VERIFIED, needs Solia's artifacts |
| EuRoC re-run | NOT VERIFIED here (network) |

**PARTIALLY READY - REMAINING BLOCKERS.** Ready for the next Level 3 step (offline replay of Solia's
SITL recordings with the fixed monitor). Not ready for Level 4 or 5: a live module and a live MAVLink
sender do not exist (the ODOMETRY packing does), and the closed-loop estimator configuration is not decided.

## 13. Follow-up: iterated update, recovery after a lock-out, ODOMETRY output

Done after the first push, on the owner's request. The two estimator changes are switches that are
off by default: with `config/vio.yaml` as committed, the 48 benchmark runs give output identical to
the first audit commit (every column but the timings). Turning either on is the owner's decision.

### 13.1 Iterated MSCKF update (`filter.iterated_update.iterations`, default 1 = off)

What it does: after the usual gated update (which decides which tracks pass), the stacked update is
linearized again at the updated clones and applied from the same prior (Gauss-Newton, the residual
corrected by `H (x0 - x_i)` over the clone blocks), `iterations - 1` more times. Code:
`Msckf::stacked_update` with `prior`, `src/msckf.cpp`.

6 seeds, median, 2 iterations against 1 (3 iterations were close to 2):

| Scenario | ATE | Velocity NEES | Notes |
|---|---|---|---|
| fig8 | 0.194 % -> 0.126 % | | |
| line_sturn | 1.51 % -> 0.39 % | 13 -> 1.6 | |
| line_speed | 6.31 % -> 0.48 % | 55 -> 2.6 | |
| approach_hover | 0.226 % -> 0.202 % | | |
| line_const | 12.9 % -> 14.3 % | 54 -> 142 | the new "velocity not observed" cap is set on 30 % of rows instead of 84 %, and 67 % of the rows with more than 1 m/s error are GOOD: the iteration makes the covariance shrink further on the unobservable leg and hides the drift from the monitor |
| loop_const | 4.9 % -> 6.0 % | | |
| loop_sturn | 0.49 % -> 0.59 % | | |
| hover | worse: max velocity error 5.8 -> 9.3 m/s | | |

Rendered 30 s session: 0.119 % -> 0.124 %. Drift-noise sessions (track drift on, track age 72):
1.41 -> 2.76 %, 2.37 -> 1.89 %, 5.82 -> 1.74 %.

Conclusion: a real gain where there is excitation (turns, speed changes), a loss where there is none,
and on constant-speed legs it defeats the B4 detection. It does not fix S2. Recommendation: keep it
off; if it is wanted for its gains, it needs a guard that falls back to one iteration while the
velocity-not-observed cap is set, and the benchmark again.

### 13.2 Recovery after a visual lock-out (`filter.recovery.enabled`, default false)

What it does: when the visual lock-out fail (B5, `FAIL_VISUAL_REJECTED`) has lasted
`after_lockout_s` (3 s), `Filter::restart_uncertain` drops every correlation of velocity, gyro and
accelerometer biases and td, sets their variances to the configured sigmas (3 m/s, 0.01 rad/s,
0.2 m/s^2, 10 ms) and adds (2 deg)^2 to the attitude variance. The mean is not moved. Position keeps
its value and variance. At most one restart per `cooldown_s` (5 s). `vio_replay` prints how many
restarts happened. No GPS or ground truth is used.

Fault replays (one seed each, error against ground truth; "bad rows GOOD" = share of rows with more
than 1 m/s velocity error that the monitor called GOOD):

| Session, fault | Off: max vel error, position error at the end | On (after 3 s): same | Restarts |
|---|---|---|---|
| fig8_1, frozen 5 s | 20.4 m/s, 355 m | 4.8 m/s, 12 m | 1 |
| fig8_1, frozen 10 s | 30.9 m/s, 638 m | 13.3 m/s, 165 m | 1 |
| approach_hover_1, frozen 5 s | 5.1 m/s, 24 m | 4.3 m/s, 9 m | 1 |
| approach_hover_1, frozen 10 s | 15.5 m/s, 192 m | 12.9 m/s, 180 m | 1 |
| fig8_2, frozen 5 s and 10 s | 1.2 / 3.1 m/s | same (no restart) | 0 |
| any session, frozen 2 s | | same (no restart) | 0 |
| fig8_1, outliers 5 s | 0.66 m/s, 0.9 m | 2.9 m/s, 1.3 m | 1 |
| fig8_2, outliers 5 s | 1.1 m/s, bad rows GOOD 0.14 | 2.7 m/s, bad rows GOOD 0.61 | 1 |

With the restart at once (after 0 s) instead of after 3 s, it also fired on 2 s freezes the filter
survives by itself and made them worse, and once (approach_hover_1, outliers) it diverged to 22 m/s.
Fault-free: 0 restarts on all 54 sessions of the benchmark folder (the 48 benchmark runs and 6 extra).

Conclusion: it turns the worst freezes from hundreds of meters into tens, but it also makes some
faults the filter would survive worse, and after a restart the monitor goes back to GOOD while the
velocity error is still above 1 m/s (bad rows GOOD up to 0.61). That second point is a safety problem:
the monitor would need a "recovering" state (for example DEGRADED until the velocity sigma has come
back down) before this is turned on. Recommendation: keep it off, owner decision D2.

### 13.3 MAVLink ODOMETRY output (`vio_replay --odometry-out file [--sysid N]`)

`include/vio/mavlink_odometry.h`, `src/mavlink_odometry.cpp`: message 331 packed by hand (no MAVLink
library), MAVLink 2 frame, X.25 checksum with CRC_EXTRA 91, trailing zeros cut. Contents follow
ARDUPILOT_SETUP.md sections 3 and 5: `frame_id` 20 (LOCAL_FRD), `child_frame_id` 12 (BODY_FRD), IMU
position NED, attitude body to NED, velocity in body FRD, body rates (gyro minus bias), the real
[p, theta] covariance (upper triangle), the body velocity covariance from the [theta, v] covariance,
rate covariance from the gyro bias variance plus the white noise over the rate window, estimator type
VIO, component 197. LOST: NaN position and velocity, first covariance element NaN, quality -1.
DEGRADED / GOOD: the monitor score. Velocity NaN when the monitor says it is not valid.
`reset_counter` stays 0 (nothing in the filter jumps the position).

Checks: `test_mavlink_odometry` compares a whole frame byte for byte with pymavlink 2.4 and the body
velocity covariance with a numerical Jacobian. `tools/check_odometry.py odom.bin run.csv` decodes the
file with pymavlink and compares every message with the CSV row of the same run: 458 of 458
(fig8_1 with a frozen fault, 232 with quality -1) and 2101 of 2101 (line_sturn_1) passed.

Limits: offline only (a file, no serial or UDP port, no live process). One message per update frame,
which is 5 Hz with the synthetic replay config: ArduPilot calls the source unhealthy after 300 ms
without a message, so a live sender should send at the camera rate or at least 10 Hz. The 4.6.3
posErr mapping problem (ARDUPILOT_SETUP.md section 3) is unchanged: what is sent is the honest
covariance. Not tried against SITL (NOT VERIFIED).

## Addendum: rendered images, tracker inside the replay

Session: `tools/gen_synthetic.py fig8_tilt --speed 12 --radius 50 --height 25`, rendered with
`tools/render_ground.py fig8_tilt fig8_tilt_img --duration 30` (764 frames), replayed with
`config/vio.yaml`, `replay_synthetic.yaml`, `replay_render.yaml` on this branch.

| Run | ATE | Monitor | Notes |
|---|---|---|---|
| no fault | 0.119 % | GOOD 96.9 %, no frozen or lock-out fails | tracker 5.05 ms per frame with PNG decoding, filter 0.74 + visual 1.34 ms per update frame (container CPU) |
| `--inject frozen:12:4` | 0.315 % | DEGRADED then LOST during the freeze, GOOD again after it | 19 frozen fails: KLT on a repeated image gives exactly zero motion, as assumed |
| `--inject blackout:12:3` | 0.191 % | DEGRADED, LOST, back to GOOD | |

So the frozen check works on real KLT tracks and did not fire on the clean render.
