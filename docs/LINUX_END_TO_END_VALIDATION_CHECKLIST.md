# Linux end-to-end validation checklist (for Solia's machine)

Goal: turn the NOT VERIFIED items of `docs/FULL_VIO_CODE_AUDIT_AND_FIX_REPORT.md` into evidence, in
the Linux + NVIDIA environment that already brings up Gazebo and SITL. Use that environment as it is;
nothing here rebuilds Docker or Gazebo.

Rules for this checklist:

- SITL only. Nothing touches the real flight controller or the Pi.
- Steps 1-9 are disarmed or offline. Step 11 (a recorded flight) arms the **simulated** drone with
  `sim/fly_record.py`; run it only if the team agreed to SITL flights. No real arming, takeoff or
  landing anywhere.
- Do not change `AHRS_EKF_TYPE`, any `EK3_*` source or any failsafe parameter. Step 10 changes one
  logging parameter in SITL only, reads it back and restores it.
- Every step writes into one folder, `$OUT`, so the whole result is one archive (step 12).

```
export REPO=~/uav-vio-navigation          # your checkout
export SIM_DIR=~/sim                      # as used by sim/run_sim.sh
export WORLD=~/sim/world_line
export OUT=~/vio_validation_$(date +%Y%m%d_%H%M)
mkdir -p "$OUT"
```

## 1. Source and build

```
cd "$REPO"
git fetch origin
git status --short                                   > "$OUT/01_git_status.txt"
git log --oneline -5                                 > "$OUT/01_git_log.txt"
git diff                                             > "$OUT/01_local_diff.patch"
git branch -a --contains d8bbf59                     > "$OUT/01_branches_with_fix.txt"
git checkout claude/project-thread-4p48go            # the audit branch, once it is pushed
git merge --no-edit origin/fix/sim-bringup-fd39b04   # your launcher fixes on top (merges cleanly)
git rev-parse HEAD                                   > "$OUT/01_head.txt"
cmake -S . -B build -G Ninja && cmake --build build 2>&1 | tee "$OUT/01_build.log"
ctest --test-dir build --output-on-failure 2>&1 | tee "$OUT/01_ctest.log"
python3 sim/test_make_session.py 2>&1 | tee "$OUT/01_session_test.log"
```

Expected: `100% tests passed, 0 tests failed out of 8` and `ok` from the session test.
Why: proves which code produced every later number; your launcher fixes must still be in.
Merge in a scratch branch and do not push it; if the merge does not apply, stop and send the output.

## 2. Machine, driver and container

```
{ uname -a; cat /etc/os-release; nvidia-smi; nvidia-smi --query-gpu=name,driver_version --format=csv;
  docker version 2>/dev/null; docker images --digests 2>/dev/null | head -20; } > "$OUT/02_machine.txt" 2>&1
```

Inside the container you run Gazebo in (if you use one):

```
{ glxinfo -B 2>/dev/null || echo "no glxinfo"; echo; env | grep -E 'NVIDIA|__GLX|__EGL|GZ_|LIBGL|DISPLAY|QT_QPA' ; } > "$OUT/02_renderer.txt" 2>&1
```

Expected: `OpenGL renderer string` names the NVIDIA GPU, not `llvmpipe`.
Why: Gazebo on `llvmpipe` is CPU rendering; its timing says nothing about the deployment.

## 3. Start the simulator (disarmed) and record its timing

Terminal 1:

```
cd "$REPO"
sim/run_sim.sh "$WORLD" 2>&1 | tee "$OUT/03_run_sim.log"
```

Terminal 2, after `Waiting for connection` appears in `$WORLD/sitl/sitl.log`, for 60 s:

```
gz topic -l                                     > "$OUT/03_topics.txt"
timeout 60 gz topic -e -t /stats -n 600         > "$OUT/03_world_stats.txt"   # real time factor, sim time
grep -iE 'ogre|render|egl|gpu|error|warn' "$WORLD/gazebo.log" > "$OUT/03_gazebo_render_lines.txt"
```

Expected: the world stats show a real time factor near the `--rtf` of `make_world.py` (1.0 by default).
Why: Gazebo rendering speed and RTF must be separated from estimator time (the brief's Mac issue).

## 4. Loaded world and sensors

```
gz topic -i -t <camera topic from 03_topics.txt>  > "$OUT/04_camera_topic_info.txt"
cp "$WORLD/camera.yaml" "$OUT/04_camera.yaml"
grep -nE '<camera|<lens|<update_rate|<horizontal_fov|<width|<height|<imu|<plugin' "$WORLD/world.sdf" "$WORLD"/models/*/model.sdf > "$OUT/04_sdf_sensors.txt"
```

Why: the replay assumes the equidistant lens with fx = fy = 340 px and the `T_BS` of `make_world.py`.

## 5. SITL parameters actually in use (read back, not set)

With `mavproxy.py --master tcp:127.0.0.1:5760` (or your GCS) connected to the running, disarmed SITL:

```
param show AHRS_EKF_TYPE
param show EK3_*
param show EK2_ENABLE
param show GPS*_TYPE
param show LOG_*
param show INS_GYRO_FILTER
param show INS_ACCEL_FILTER
param show SIM_*
param save /tmp/sitl_params_now.parm
```

Copy `/tmp/sitl_params_now.parm` to `$OUT/05_sitl_params.parm`, the console output to `$OUT/05_params.txt`.
Also send the parameter files and the command line your Docker setup gives SITL (`ps -ef | grep arducopter`).

Why: the repo's scripts do not set `AHRS_EKF_TYPE`, and 4.6.3 defaults to 3 (EKF3). Your runs showed
10 (the SIM backend, simulator truth, fixed `EKF_STATUS_REPORT` 895 and zero variances). We need to
know which file sets it. Do not change it: it is an architecture decision (report section 9).

## 6. EKF_STATUS_REPORT and estimator source (disarmed)

```
python3 - <<'EOF' > "$OUT/06_ekf_status.txt"
from pymavlink import mavutil
m = mavutil.mavlink_connection("tcp:127.0.0.1:5760")
m.wait_heartbeat()
for name in ("EKF_STATUS_REPORT", "AHRS2", "GPS_RAW_INT", "LOCAL_POSITION_NED", "SYS_STATUS"):
    msg = m.recv_match(type=name, blocking=True, timeout=10)
    print(name, msg)
EOF
```

Expected with type 10: flags 895, all variances 0 (fixed by `AP_AHRS_SIM`). With type 3: changing
variances and flags. Why: tells whether anything in the run reflects a real estimator.
Use whatever port your setup exposes if 5760 is taken by the GCS (one client per port).

## 7. Recorded sensor streams: rates, gaps, clocks (offline, from a session)

Needs a recording from step 11 or one you already have (`~/datasets/sim/<name>`). Then:

```
S=~/datasets/sim/<name>
python3 - "$S" <<'EOF' > "$OUT/07_stream_timing.txt"
import sys, numpy as np
s = sys.argv[1]
def stamps(f):
    return np.array([int(l.split(',')[0]) for l in open(f) if l[0].isdigit()])
for name, f in (("imu", s + "/mav0/imu0/data.csv"), ("camera", s + "/mav0/cam0/data.csv")):
    t = stamps(f); d = np.diff(t) * 1e-9
    print(f"{name}: n {len(t)}  rate {1/np.median(d):.2f} Hz  dt min {d.min()*1e3:.2f} ms  max {d.max()*1e3:.2f} ms  "
          f"p99 {np.percentile(d,99)*1e3:.2f} ms  non-increasing {(d<=0).sum()}  gaps>2x {(d>2*np.median(d)).sum()}")
EOF
```

Expected: IMU about 200 Hz (or what SITL streams), no non-increasing stamps, camera at the world's
rate with no gap above 0.1 s. Why: timestamp order, duplicates and gaps are what B2, B3 and the IMU gap
handling depend on; the loader now refuses repeated camera stamps, so a failure here is a real finding.

Accelerometer against gyro alignment (Solia's open question), from the same session:

```
python3 - "$S" <<'EOF' > "$OUT/07_accel_gyro_lag.txt"
import sys, numpy as np
s = sys.argv[1]
I = np.genfromtxt(s + "/mav0/imu0/data.csv", delimiter=",", comments="#")
G = np.genfromtxt(s + "/mav0/state_groundtruth_estimate0/data.csv", delimiter=",", comments="#")
t = I[:, 0] * 1e-9; dt = np.median(np.diff(t))
def lag(x, y):
    x = (x - x.mean()) / x.std(); y = (y - y.mean()) / y.std()
    c = np.correlate(x, y, "full"); k = np.argmax(c) - (len(y) - 1)
    return k * dt * 1e3
gt_v = np.stack([np.interp(I[:, 0], G[:, 0], G[:, k]) for k in (8, 9, 10)], 1)
acc_true = np.gradient(gt_v, t, axis=0)              # world (NED) acceleration from the ground truth
# |specific force| = |a - g| in any frame, so no attitude is needed. Positive lag: the IMU is late.
print("IMU rate (Hz):", 1 / dt)
print("accel lag against ground truth (ms):", lag(np.linalg.norm(I[:, 4:7], axis=1),
                                                np.linalg.norm(acc_true - [0, 0, 9.81], axis=1)))
EOF
```

Compare with the gyro delay that `fly_record.py` prints from its clock-alignment turns. Why: tells
whether the accel lags the gyro in the SITL stream (INS filters 20 / 80 Hz) and by how much; if it does,
sessions need `fc_filtered: true` so the replay shifts the accel. NOT VERIFIED until then. The ground
truth velocity is differentiated, so run it on a flight with clear accelerations (the takeoff and turns).

## 8. VIO on the recording: freshness, covariance and quality states

```
build/vio_replay "$S" --mode vio --config config/vio.yaml --config config/replay_sim.yaml \
    --out "$OUT/08_vio.csv" 2>&1 | tee "$OUT/08_vio_replay.log"
python3 tools/metrics.py "$OUT/08_vio.csv" "$S"      2>&1 | tee "$OUT/08_metrics.txt"
python3 tools/consistency.py "$OUT/08_vio.csv" "$S"  2>&1 | tee "$OUT/08_consistency.txt"
python3 tools/scale.py "$OUT/08_vio.csv" "$S"        2>&1 | tee "$OUT/08_scale.txt"
python3 - "$OUT/08_vio.csv" <<'EOF' > "$OUT/08_quality_summary.txt"
import sys, numpy as np
f = sys.argv[1]
h = open(f).readline().lstrip('#').strip().split(','); c = {k: i for i, k in enumerate(h)}
E = np.genfromtxt(f, delimiter=',', skip_header=1)
q = E[:, c['q_state']].astype(int); fails = E[:, c['q_fails']].astype(int); caps = E[:, c['q_caps']].astype(int)
print("rows", len(q), "GOOD/DEGRADED/LOST", [round(float(np.mean(q == k)), 3) for k in range(3)])
for bit, name in [(1,'features'),(2,'cells'),(4,'fb rate'),(8,'inliers'),(16,'joint gate'),(32,'imu rate'),(64,'imu gap'),(128,'td change'),(256,'speed'),(512,'frozen'),(1024,'visual lock-out')]:
    print(f"fail {name:16s} {np.mean((fails & bit) > 0):.3f}")
for bit, name in [(1,'few tracks'),(2,'old landmarks'),(4,'velocity not observed')]:
    print(f"cap  {name:16s} {np.mean((caps & bit) > 0):.3f}")
for k in ('ms_track', 'ms_propagate', 'ms_update'):
    x = E[:, c[k]]; print(f"{k}: median {np.median(x):.2f} ms, p99 {np.percentile(x, 99):.2f} ms, max {x.max():.2f} ms")
EOF
```

Expected: the filter starts (static start on the ground), no `frames late`, metrics and NEES printed.
Acceptance for this level (Level 3, offline): position NEES and velocity NEES reported; any row with a
large error should not be GOOD (`08_quality_summary.txt` against `08_metrics.txt`). Why: this is the
first VIO result on Gazebo images; nothing comparable exists yet. Times here are replay times on your
CPU (images decoded from PNG), not Pi times and not live latency.

The ODOMETRY messages the module would send for this recording (offline, a file; needs
`pip install pymavlink` for the check):

```
build/vio_replay "$S" --mode vio --config config/vio.yaml --config config/replay_sim.yaml \
    --out "$OUT/08_vio_odom.csv" --odometry-out "$OUT/08_odometry.bin" > "$OUT/08_odometry.log" 2>&1
python3 tools/check_odometry.py "$OUT/08_odometry.bin" "$OUT/08_vio_odom.csv" | tee "$OUT/08_odometry_check.txt"
```

Expected: `ok`, one message per row. Why: the same bytes will go to the FC later; this shows they
decode with the standard MAVLink library and match the estimate. Nothing is sent to SITL here.

Live freshness and end-to-end latency cannot be measured: there is no live VIO process yet.

## 9. Fault replays on the same recording

```
for f in blackout:60:3 frozen:60:5 outliers:60:5:0.3:20 imu_gap:60:0.5; do
  n=$(echo $f | tr ':' '_')
  build/vio_replay "$S" --mode vio --config config/vio.yaml --config config/replay_sim.yaml --inject $f \
      --out "$OUT/09_$n.csv" > "$OUT/09_$n.log" 2>&1
done
```

Expected: frozen gives LOST within about 3 s of its start; the other faults DEGRADED or LOST during
the fault. Why: checks the new monitor checks on real KLT tracks of Gazebo images (only synthetic and
rendered data so far).

## 10. DataFlash while disarmed (SITL only, temporary)

```
param show LOG_DISARMED          # expect 0, write it down
param set LOG_DISARMED 1
param show LOG_DISARMED          # read back: must say 1
# wait 60 s disarmed
param set LOG_DISARMED 0
param show LOG_DISARMED          # read back: must say 0
```

Then copy the newest `$WORLD/sitl/logs/*.BIN` (or the folder your SITL writes) to `$OUT/10_disarmed.BIN`,
with the console output in `$OUT/10_log_param_readback.txt`. Scope: this SITL instance only; `run_sim.sh`
starts SITL with `-w`, so the next start has the defaults again. Why: `LOG_DISARMED=0` means no log
while disarmed, by design; a BIN gives XKF / AHR2 / IMU messages for the estimator questions.

## 11. A recorded open-loop flight (simulated drone only, needs the team's OK)

As `sim/README.md` steps 4-7: `sim/fly_record.py ~/datasets/sim/<name> --route straight --leg 200`,
then steps 7-9 above on it. Keep `$WORLD/sitl/logs/*.BIN` of the flight as `$OUT/11_flight.BIN` and
the `fly_record.py` output as `$OUT/11_fly_record.log`. With the current architecture the autopilot
flies on its own estimate (SIM or EKF3 on simulated GPS); the VIO does not steer. Not a Level 4 or 5
test.

## 12. What to send back

```
tar czf ~/vio_validation.tgz -C "$(dirname "$OUT")" "$(basename "$OUT")"
```

Without images; add 3 camera images from the session if step 8 looks wrong.

| Artifact | Why it matters |
|---|---|
| 01_* | which commit and local changes produced the numbers; CTest on your machine |
| 02_* | proves NVIDIA rendering (not llvmpipe); container identity |
| 03_* | real time factor and rendering problems, separate from the estimator |
| 04_* | camera model and mounting the replay assumes |
| 05_* | which estimator SITL runs and where `AHRS_EKF_TYPE=10` comes from |
| 06_* | whether `EKF_STATUS_REPORT` reflects a real estimator |
| 07_* | sensor rates, gaps, duplicates; accel against gyro lag |
| 08_* | Level 3 result: accuracy, NEES, quality states, replay timing |
| 09_* | monitor checks on Gazebo tracks |
| 10_* | disarmed DataFlash evidence and the parameter read-back |
| 11_* | flight log, only if a flight was approved |

## Acceptance

| Level | Passed when |
|---|---|
| 1 | step 1: 8/8 CTest and the session test on your machine |
| 2 | steps 2-4: NVIDIA renderer, RTF recorded, sensors as configured |
| 3 | steps 7-9: VIO replay of a Gazebo recording with metrics, NEES and monitor states, frozen fault LOST |
| 4 | not possible yet: no MAVLink output |
| 5 | not possible yet |
