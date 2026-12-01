#!/usr/bin/env python3
"""Decode the MAVLink ODOMETRY frames vio_replay writes (--odometry-out) with pymavlink and check
them against the CSV of the same run (--out): every frame parses with a good checksum, one frame
per row, same time, position, attitude, body velocity, quality and covariance, and the frame ids
ArduPilot 4.6.3 accepts (docs/ARDUPILOT_SETUP.md section 3).

usage: check_odometry.py odometry.bin trajectory.csv      (needs: pip install pymavlink)
"""
import csv
import sys

import numpy as np
from pymavlink.dialects.v20 import common as mavlink

from compare_trajectory import read_trajectory


def quat_rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def parse_file(bin_path):
    """All MAVLink messages in a file of concatenated frames, and the number of parse errors."""
    mav = mavlink.MAVLink(None)
    mav.robust_parsing = False
    msgs = []
    data = open(bin_path, "rb").read()
    for i in range(0, len(data), 4096):
        for m in mav.parse_buffer(data[i:i + 4096]) or []:
            msgs.append(m)
    return msgs, mav.total_receive_errors


def main(bin_path, csv_path):
    msgs, errors = parse_file(bin_path)
    bad = compare(msgs, csv_path, errors)
    n_lost = sum(1 for m in msgs if getattr(m, "quality", 0) == -1)
    print(f"{len(msgs)} ODOMETRY messages, {n_lost} with quality -1: {'ok' if not bad else 'FAIL'}")
    return 0 if not bad else 1


def compare(msgs, csv_path, errors=0):
    """Checks decoded ODOMETRY messages against the CSV rows of the same run; returns the problems."""
    try:
        header, parsed = read_trajectory(csv_path)
    except (OSError, ValueError, ArithmeticError, csv.Error) as exc:
        print("FAIL", exc)
        return [str(exc)]
    rows = np.array([r[1:] for r in parsed], dtype=float)
    col = {k: i for i, k in enumerate(header[1:])}
    bad = []
    if errors:
        bad.append(f"{errors} frames failed to parse")
    if len(msgs) != len(rows):
        bad.append(f"{len(msgs)} messages for {len(rows)} rows")
    quality_cols = "q_state" in col
    for k, (m, r) in enumerate(zip(msgs, rows)):
        if m.get_type() != "ODOMETRY":
            bad.append(f"message {k}: {m.get_type()}")
            continue
        if m.frame_id != 20 or m.child_frame_id != 12 or m.estimator_type != 3:
            bad.append(f"message {k}: frames {m.frame_id}/{m.child_frame_id}, estimator {m.estimator_type}")
        if m.get_srcComponent() != 197:
            bad.append(f"message {k}: component {m.get_srcComponent()}")
        want_time = parsed[k][0] // 1000
        if m.time_usec != want_time:
            bad.append(f"message {k}: time {m.time_usec} vs {want_time}")
        q = np.array(r[[col["q_w"], col["q_x"], col["q_y"], col["q_z"]]])
        if not np.allclose(m.q, q.astype(np.float32), atol=1e-6):
            bad.append(f"message {k}: attitude")
        pos_valid = r[col["q_pos_valid"]] == 1 if quality_cols else True
        vel_valid = r[col["q_vel_valid"]] == 1 if quality_cols else True
        p = np.array([m.x, m.y, m.z])
        p_csv = r[[col["p_x"], col["p_y"], col["p_z"]]]
        if pos_valid != np.isfinite(p).all() or (pos_valid and not np.allclose(p, p_csv.astype(np.float32), atol=1e-3)):
            bad.append(f"message {k}: position {p} vs {p_csv} (valid {pos_valid})")
        v = np.array([m.vx, m.vy, m.vz])
        v_body = quat_rot(q).T @ r[[col["v_x"], col["v_y"], col["v_z"]]]
        if vel_valid != np.isfinite(v).all() or (vel_valid and not np.allclose(v, v_body, atol=1e-4)):
            bad.append(f"message {k}: body velocity {v} vs {v_body} (valid {vel_valid})")
        want_q = (-1 if not pos_valid else int(r[col["q_score"]])) if quality_cols else 0
        if m.quality != want_q:
            bad.append(f"message {k}: quality {m.quality} vs {want_q}")
        if pos_valid:
            c = [r[col[f"Cpose_{i}{j}"]] for i in range(6) for j in range(i, 6)]
            if not np.allclose(m.pose_covariance, np.float32(c), rtol=1e-4, atol=1e-12):
                bad.append(f"message {k}: pose covariance")
        elif np.isfinite(m.pose_covariance[0]):
            bad.append(f"message {k}: pose covariance not marked unknown while the position is invalid")
        if len(bad) > 20:
            break
    for b in bad[:20]:
        print("FAIL", b)
    return bad


if __name__ == "__main__":
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(*sys.argv[1:]))
