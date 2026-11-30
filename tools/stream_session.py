#!/usr/bin/env python3
"""Streams a recorded session to vio_live --listen over the "VS" protocol (include/vio/live.h), as a
live sensor source would: IMU, baro, landed flag, camera frames (feature tracks, or the images as
grey pixels) in time order, optionally paced to real time. The start references (type 7) are the
session's ground truth poses, sent first: they stand for the compass yaw and the chosen origin,
exactly as vio_replay uses them. Without --reference-from-truth nothing but sensor data is sent.

usage: stream_session.py SESSION [--port 5600] [--pace 0|1|SPEED] [--no-reference]

For checking the live input path: vio_live --listen 5600 --calibration SESSION ... must give the
same CSV as vio_replay SESSION ... (tools/test_live_stream.py).
"""
import argparse
import csv
import os
import socket
import struct
import sys
import time

import numpy as np


def rec(kind, payload=b""):
    return b"VS" + bytes([kind, 0]) + struct.pack("<I", len(payload)) + payload


def rows(path):
    out = []
    if not os.path.exists(path):
        return out
    with open(path) as f:
        for r in csv.reader(f):
            if r and not r[0].startswith("#"):
                out.append(r)
    return out


def load(session):
    m = os.path.join(session, "mav0")
    ev = []  # (t, order, bytes)
    for r in rows(os.path.join(m, "imu0", "data.csv")):
        t = int(r[0])
        v = [float(x) for x in r[1:7]]
        ev.append((t, 0, rec(1, struct.pack("<q6d", t, *v))))
    for r in rows(os.path.join(m, "baro0", "data.csv")):
        ev.append((int(r[0]), 2, rec(3, struct.pack("<qd", int(r[0]), float(r[1])))))
    for r in rows(os.path.join(m, "landed0", "data.csv")):
        ev.append((int(r[0]), 3, rec(4, struct.pack("<qi", int(r[0]), int(float(r[1]))))))
    feats = os.path.join(m, "cam0", "features.csv")
    if os.path.exists(feats):
        frames = {}
        order = []
        for r in rows(feats):
            t = int(r[0])
            if t not in frames:
                frames[t] = []
                order.append(t)
            if int(float(r[1])) >= 0:
                frames[t].append((int(float(r[1])), float(r[2]), float(r[3])))
        for t in order:
            f = frames[t]
            payload = struct.pack("<qi", t, len(f)) + b"".join(struct.pack("<qdd", i, u, v) for i, u, v in f)
            ev.append((t, 1, rec(6, payload)))
    else:
        import cv2
        for r in rows(os.path.join(m, "cam0", "data.csv")):
            t = int(r[0])
            path = os.path.join(m, "cam0", "data", r[1].strip())
            ev.append((t, 1, ("image", t, path)))
    ev.sort(key=lambda e: (e[0], e[1]))
    refs = []
    for r in rows(os.path.join(m, "state_groundtruth_estimate0", "data.csv")):
        t = int(r[0])
        p = [float(x) for x in r[1:4]]
        q = [float(x) for x in r[4:8]]
        # As the C++ session loader: velocity and biases only from full EuRoC rows (17 columns).
        v = [float(x) for x in r[8:11]] if len(r) >= 17 else [0.0, 0.0, 0.0]
        if len(r) >= 17:  # EuRoC ground truth with biases: sent too, as vio_replay uses them
            b = [float(x) for x in r[11:17]]
            refs.append(rec(7, struct.pack("<q16d", t, *p, *q, *v, *b)))
        else:
            refs.append(rec(7, struct.pack("<q10d", t, *p, *q, *v)))
    return ev, refs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session")
    ap.add_argument("--port", type=int, default=5600)
    ap.add_argument("--pace", type=float, default=0, help="0: as fast as possible, 1: real time, N: N x real time")
    ap.add_argument("--no-reference", action="store_true", help="do not send the ground truth as start reference")
    ap.add_argument("--connect-timeout", type=float, default=10)
    a = ap.parse_args()
    ev, refs = load(a.session)
    s = None
    deadline = time.monotonic() + a.connect_timeout
    while s is None:
        try:
            s = socket.create_connection(("127.0.0.1", a.port), timeout=5)
        except OSError:
            if time.monotonic() > deadline:
                sys.exit(f"error: nobody listens on 127.0.0.1:{a.port}")
            time.sleep(0.1)
    kinds = {e[1] for e in ev}  # 0 imu, 1 camera, 2 baro, 3 landed
    s.sendall(rec(8, bytes([sum(1 << k for k in kinds)])))
    if not a.no_reference:
        s.sendall(b"".join(refs))
    t0, w0 = ev[0][0], time.monotonic()
    n = 0
    for t, _, data in ev:
        if a.pace > 0:
            due = w0 + (t - t0) * 1e-9 / a.pace
            d = due - time.monotonic()
            if d > 0:
                time.sleep(d)
        if isinstance(data, tuple):
            import cv2
            img = cv2.imread(data[2], cv2.IMREAD_GRAYSCALE)
            data = rec(2, struct.pack("<qii", data[1], img.shape[1], img.shape[0]) + img.tobytes())
        s.sendall(data)
        n += 1
    s.sendall(rec(5))
    s.close()
    print(f"sent {n} records and {0 if a.no_reference else len(refs)} references")


if __name__ == "__main__":
    main()
