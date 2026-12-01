# Remaining blockers

What stands between this branch and a validated system, after the project completion phase
(`docs/FULL_IMPLEMENTATION_AND_FIX_REPORT.md`). Categories as in that report, section 9: C = implemented
but NOT VERIFIED here, D = needs an owner or team decision, E = needs hardware or another environment.

## 1. Needs the Linux SITL machine (category C)

| # | Blocker | What unblocks it |
|---|---|---|
| C1 | VIO on Gazebo images: accuracy, NEES, monitor states, frozen-frame skip and RECOVERING on real KLT tracks | `LINUX_VALIDATION_HANDOFF.md` items 8, 9 |
| C2 | live application on that machine: live equals replay, latency with PNG decoding | item 10 |
| C3 | `sim/live_bridge.py`: never run (written against the Gazebo and pymavlink APIs, tested offline only) | item 11; expect fixes on the first run |
| C4 | camera / accelerometer timing in the SITL stream (does the accel lag the gyro; does `td` settle) | item 7 |
| C5 | whether SITL runs EKF3 or the SIM backend (`AHRS_EKF_TYPE`), and where that is set | items 5, 6 |
| C6 | ODOMETRY into SITL EKF3 and whether it is fused (VISO / XKF logs) | items 13 to 15, after D1 |

## 2. Needs a decision (category D)

| # | Decision | Evidence so far | Recommendation |
|---|---|---|---|
| D1 | Run part C of the handoff (EKF3 ExtNav in SITL) | none yet | yes, after part B passes; SITL only, parameters saved and restored |
| D2 | Recovery restarts (`filter.recovery.enabled`) | mixed (audit 13.2); with RECOVERING: 653 rows above 1 m/s against 479 without restarts over 64 fault runs | keep off |
| D3 | RECOVERING thresholds (`quality.recovering`: 2 s, 10 visual frames, sigma growth 1.1) | removes most bad rows after LOST; costs 3 to 5 points of availability on clean manoeuvring runs, more after faults | keep on with these values until SITL data; tune there |
| D4 | `reset_counter` in ODOMETRY: always 0. After RECOVERING the position can differ from what the EKF dead-reckoned while ODOMETRY reported invalid position and velocity; ArduPilot treats a changed `reset_counter` as a position reset | not tested (needs C6) | decide with the part C results; incrementing it when GOOD comes back after RECOVERING is the candidate |
| D5 | Iterated update with the excitation guard (`iterations: 2`, `guard: excitation`, 0.5 m/s^2) | better ATE and NEES on held-out synthetic seeds; worse on loop_sturn seeds 1-6; synthetic only | try in SITL; default stays off |
| D6 | `filter.imu_gap_noise` (off) | strong evidence for on (audit S5) | owner review |
| D7 | Covariance inflation or noise changes for straight legs (S1, S2) | NEES about 50 on constant-speed legs | owner's decision; the monitor already caps those legs at DEGRADED |
| D8 | ODOMETRY rate: one per update frame (5 Hz with `update_stride` 6) | ArduPilot accepts it; whether EKF3 wants more is unknown | check in part C; changing the stride changes the estimator |
| D9 | Earlier open owner decisions (firmware 4.6.3 or 4.7.3, MAVLink logging, GNSS logger, license) | `HANDOFF.md` section 2 | unchanged |

## 3. Needs hardware or a design change (category E and estimator limits)

| # | Blocker | Note |
|---|---|---|
| E1 | Pi camera adapter and MAVLink input adapter for `vio_live` (only session and TCP stream sources exist) | needs the Pi, the camera and the FC on USB; the `SensorSource` interface in `include/vio/live.h` is where they go |
| E2 | Build and timing on the Pi 5 (aarch64) | owner's OK before any SSH or install on it |
| E3 | Real calibration (camera, camera-IMU extrinsics and td, IMU noise) | `CALIBRATION.md` |
| E4 | Real flights with ground truth | GNSS logger not chosen |
| L1 | Hover without landmarks (S4): after a blackout in a hover no landmark is made again and the velocity drifts; RECOVERING now withholds it (up to 54 % of rows invalid on approach_hover fault runs) | estimator design work |
| L2 | Scale drift on straight legs and constant turns (S1, S2) | detected (DEGRADED cap), not solved |
| L3 | Online td overconfident (S3) | audit section 7 |

## 4. Not a blocker, but do not misread

- A successful UDP transmission (tests, listener) proves the bytes and the timing, not that a flight
  controller fuses them, and not closed-loop flight.
- All accuracy numbers are synthetic or rendered. Simulator ground truth scores the estimate; it is
  not GNSS-denied navigation.
