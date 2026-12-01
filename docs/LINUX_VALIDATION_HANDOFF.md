# Linux validation handoff (for Solia's machine)

Supersedes `docs/LINUX_END_TO_END_VALIDATION_CHECKLIST.md` for this branch (that file stays as the
detailed reference for items 2 to 9; the commands there still apply). New here: the live
application, ODOMETRY over UDP, the SITL live bridge, RECOVERING, the frozen-frame skip, and an
optional EKF3 ExtNav part that needs the team's approval first.

Nothing in this file was run on Linux SITL or Gazebo by Claude: there is no GPU, Gazebo or SITL in
its container. Every item here is NOT VERIFIED until you run it.

## Rules

- SITL only. Nothing touches the real flight controller, the Pi or a real vehicle.
- Part B (items 1 to 12) is open loop: the autopilot flies on its own estimate (SIM backend or EKF3 on
  simulated GPS), our ODOMETRY goes only to a local test receiver, never into SITL.
- Part C (items 13 to 15) sends our ODOMETRY into SITL's EKF3. Only if the team approved it, only in
  SITL, only after item 13 has saved the parameters, and item 15 restores them.
- Do not change failsafe parameters. Do not arm or fly except a SITL flight the team agreed to
  (`sim/fly_record.py`). A message that arrives at SITL is not closed-loop flight, and simulator ground
  truth is not GNSS-denied navigation.
- Every item writes into `$OUT`, so the result is one archive.

```
export REPO=~/uav-vio-navigation
export SIM_DIR=~/sim
export WORLD=~/sim/world_line
export OUT=~/vio_validation_$(date +%Y%m%d_%H%M)
mkdir -p "$OUT"
pip install pymavlink     # for the listener and the checks, if not installed
```

## Part A: what to expect

| Thing | Expected on a working setup |
|---|---|
| CTest | 17 of 17 pass (`udp_end_to_end` and the UDP cases in `offline_tooling` skip without pymavlink; `live_stream` and `metrics` need numpy) |
| `vio_live --session S` | the same CSV as `vio_replay S --mode vio` (all columns but `ms_*`) |
| ODOMETRY | one message per update frame (5 Hz at 30 fps with `update_stride` 6), LOST and RECOVERING still emit packets with `quality=-1`, NaN position and linear velocity, and unknown covariances |
| RECOVERING | with defaults, valid output resumes after the recovery checks pass (at least 2 s in RECOVERING) |

## Part B: SIM-backed open loop (no ODOMETRY into SITL)

### 1. Source, merge and build

```
cd "$REPO"
git status --short > "$OUT/01_git_status.txt"; git log --oneline -5 > "$OUT/01_git_log.txt"
git checkout claude/project-thread-4p48go
git merge --no-edit origin/fix/sim-bringup-fd39b04   # your launcher fixes; this branch does not touch sim/run_sim.sh
git rev-parse HEAD > "$OUT/01_head.txt"
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j 2>&1 | tee "$OUT/01_build.log"
ctest --test-dir build --output-on-failure 2>&1 | tee "$OUT/01_ctest.log"
python3 sim/test_make_session.py 2>&1 | tee "$OUT/01_session_test.log"
```

Merge in a scratch branch, do not push it. If the merge does not apply, stop and send the output.
Use a Release build: the paced tests compare wall time with session time.

### 2. Machine and renderer

As `LINUX_END_TO_END_VALIDATION_CHECKLIST.md` step 2 (`02_machine.txt`, `02_renderer.txt`). Expected:
the OpenGL renderer names the NVIDIA GPU, not `llvmpipe`.

### 3. Simulator up, disarmed, real time factor

As step 3 there (`03_run_sim.log`, `03_topics.txt`, `03_world_stats.txt`).

### 4. World, camera and sensors

As step 4 there (`04_*`). The replay assumes the equidistant lens, fx = fy = 340 px, and the `T_BS` of
`make_world.py`.

### 5. SITL parameters, read back only

As step 5 there: `param show AHRS_EKF_TYPE`, `EK3_*`, `GPS*_TYPE`, `LOG_*`, `INS_*_FILTER`, `SIM_*`,
`VISO_*`, then `param save /tmp/sitl_params_now.parm`, copied to `$OUT/05_sitl_params.parm`. Also
`ps -ef | grep arducopter` (which parameter files SITL is started with). Nothing is changed.

### 6. EKF_STATUS_REPORT

As step 6 there. Tells whether the run uses the SIM backend (type 10, flags 895, zero variances) or a
real EKF3.

### 7. Stream timing and the camera / accel timing issue

On a recorded session `S=~/datasets/sim/<name>` (from item 11 or an existing one): run both scripts of
step 7 there (`07_stream_timing.txt`, `07_accel_gyro_lag.txt`). Then, the same question on the live
path (bridge, item 11), from the live CSV and the bridge log:

```
grep -E "clock offset|sent" "$OUT/11_bridge.log" | tail -3 > "$OUT/07_live_clock.txt"
```

What it decides: if the accelerometer lags the gyro (SITL INS filters 20 / 80 Hz) by more than a few
ms, sessions need `fc_filtered: true` (the replay then shifts the accel), and the camera to IMU offset
`td` the filter estimates should settle near the coarse offset of the bridge plus the gyro filter
delay. Send the numbers; do not change any INS filter parameter.

### 8. VIO replay of the recording

As step 8 there (`08_*`, including `--odometry-out` and `tools/check_odometry.py`). New in the summary:
`q_state` 3 is RECOVERING; the replay also prints `frozen N update frames ... not fused` if any.
Acceptance: metrics and NEES printed; rows with a large error are not GOOD.

### 9. Fault replays

As step 9 there. Expected now: `frozen:60:5` gives LOST within about 3 s, then RECOVERING, and the
replay prints a non-zero `frozen ... not fused` count; after every fault there is RECOVERING before
GOOD.

### 10. Live replay of the recording (no SITL needed)

Use a fresh output directory. Set the deadline above the recording's wall time plus startup.

```bash
(
set -e
build/vio_replay "$S" --mode vio --config config/vio.yaml --config config/replay_sim.yaml \
    --out "$OUT/10_replay.csv" > "$OUT/10_replay.log" 2>&1
python3 tools/offline_live.py udp "$S" --live build/vio_live --reference "$OUT/10_replay.csv" \
    --config config/vio.yaml --config config/replay_sim.yaml --timeout 300 \
    --out "$OUT/10_live.csv" > "$OUT/10_identical.txt"
python3 tools/offline_live.py tcp "$S" --live build/vio_live --reference "$OUT/10_replay.csv" \
    --config config/vio.yaml --config config/replay_sim.yaml --timeout 300 \
    --out "$OUT/10_stream.csv" > "$OUT/10_stream_identical.txt"
)
```

Acceptance requires both commands to exit zero and report `identical` with a nonzero row count.
Only `vio_live` writes its trajectory CSV. The UDP supervisor binds before it starts the producer
and checks packets against the closed CSV. See `10_live.udp.log` for the packet check and
`10_live.log` for latency. The TCP supervisor waits for the bound loopback port, verifies sender
completion and input counts, and checks the closed CSV against the replay. Both paths have deadlines.

The comparator requires the same ordered schema and increasing integer nanosecond timestamps.
It accepts matched explicit NaNs, rejects malformed fields and empty trajectories, and excludes
only `ms_*` values from equality. These are acceptance criteria for the operator's recording.

### 11. Live bridge, open loop (SITL + Gazebo running; ODOMETRY to a local listener only)

Terminal 1: SITL + Gazebo (`sim/run_sim.sh`). Terminal 2:

```
python3 tools/odometry_listener.py --port 14591 --idle 30 --first-timeout 300 > "$OUT/11_listener.txt" &
build/vio_live --listen 5600 --calibration "$S" --config config/vio.yaml --config config/replay_sim.yaml \
    --out "$OUT/11_live.csv" --udp 127.0.0.1:14591 2>&1 | tee "$OUT/11_live.log" &
python3 sim/live_bridge.py --vio-port 5600 --duration 120 2>&1 | tee "$OUT/11_bridge.log"
```

No `--forward-odometry`: nothing goes back into SITL. The bridge refuses to start if `SIM_SPEEDUP`
cannot be read (not SITL). It only sets message intervals; it never arms or sets a parameter.

First disarmed on the ground (the filter starts from a still period): `11_live.log` should show the
filter starting, GOOD or DEGRADED, and the listener receiving. Then, only if the team agreed to a SITL
flight, fly `sim/fly_record.py` (or by hand) while this runs, and record the same flight with
`fly_record.py` so the live CSV can be scored offline with `tools/metrics.py` against that session.
Keep `$WORLD/sitl/logs/*.BIN` as `$OUT/11_flight.BIN`.

What to look at: the bridge's clock offset settles in the first 2 s; `dropped` and `checks` lines of
`11_live.log` are all zero; latency median and p95; `11_listener.txt` `lost_by_seq 0`, `not_increasing 0`.

### 12. DataFlash while disarmed, with read back and restore (SITL only)

```
param show LOG_DISARMED          # write the value down (expect 0)
param set LOG_DISARMED 1
param show LOG_DISARMED          # read back: 1
# 60 s disarmed with items 10 or 11 running
param set LOG_DISARMED <the value written down>
param show LOG_DISARMED          # read back: the original value
```

Console output to `$OUT/12_log_param_readback.txt`, the newest BIN to `$OUT/12_disarmed.BIN`.
`run_sim.sh` starts SITL with `-w`, so the next start has the defaults again anyway; restore it
regardless and keep the read back as evidence.

## Part C: EKF3 ExtNav in SITL (only if the team approved it)

This feeds our ODOMETRY into SITL's EKF3. It changes EKF3 source parameters in SITL. Claude did not
and will not change them; this is your and the team's decision. Use the target values of
`docs/ARDUPILOT_SETUP.md` section 10 (`VISO_TYPE`, `EK3_SRC1_*`, `GPS1_TYPE` and the rest); this file
does not repeat them so there is only one list.

### 13. Save, change in SITL, read back

```
param save "$OUT/13_before.parm"
# set the section-10 values here, in SITL only
param show VISO_*
param show EK3_SRC*
param show AHRS_EKF_TYPE
param save "$OUT/13_after.parm"
diff "$OUT/13_before.parm" "$OUT/13_after.parm" > "$OUT/13_param_diff.txt"
```

`13_param_diff.txt` must list only the parameters you meant to change. If `AHRS_EKF_TYPE` is 10 (SIM
backend), EKF3 is not what flies; changing that is part of the same team decision.

### 14. Forward ODOMETRY to SITL, on the ground, disarmed

```
build/vio_live --listen 5600 --calibration "$S" --config config/vio.yaml --config config/replay_sim.yaml \
    --out "$OUT/14_live.csv" --udp 127.0.0.1:14660 2>&1 | tee "$OUT/14_live.log" &
python3 sim/live_bridge.py --vio-port 5600 --forward-odometry 14660 --duration 120 2>&1 | tee "$OUT/14_bridge.log"
```

Then with `LOG_DISARMED` 1 (item 12, restored after), from the BIN: VISO / VISP / VISV messages (did
they arrive, with which quality), XKF4 / XKF5 innovations and test ratios for ExtNav, and
`EKF_STATUS_REPORT` flags. A message that arrives is not a fused message; a fused message is not
closed-loop flight. Any flight with this configuration is a separate team decision.

### 15. Restore and archive

```
param load "$OUT/13_before.parm"
param save "$OUT/15_restored.parm"
diff "$OUT/13_before.parm" "$OUT/15_restored.parm" > "$OUT/15_restore_diff.txt"   # must be empty
tar czf ~/vio_validation.tgz -C "$(dirname "$OUT")" "$(basename "$OUT")"
```

## What to send back

The archive. Items that matter most: `01_ctest.log` (17 of 17), `05_sitl_params.parm`,
`07_accel_gyro_lag.txt` (the timing question), `08_metrics.txt` and `08_quality_summary.txt`,
`10_identical.txt` and `10_live.log` (live equals replay on Gazebo data, timing on your CPU),
`11_*` (the bridge), `12_log_param_readback.txt`, and for part C `13_param_diff.txt`,
`14_*`, `15_restore_diff.txt`.
