#!/usr/bin/env python3
"""Listens for MAVLink ODOMETRY on a UDP port and reports what arrived (decoded with pymavlink, so
independently of our own packing code): count, rate, time gaps, sequence gaps (lost datagrams),
quality, frames. With --csv the messages are also checked one by one against the CSV that the same
run wrote (tools/check_odometry.py). A test receiver only: it never sends anything.

usage: odometry_listener.py [--port 14555] [--host 127.0.0.1] [--idle 3] [--csv run.csv] [--save file.bin]
"""
import argparse
import os
import socket
import sys
import time

from pymavlink.dialects.v20 import common as mavlink


def listen(port, host="127.0.0.1", idle_s=3.0, first_timeout_s=30.0, ready=None):
    """Receives until no datagram came for idle_s (or none at all within first_timeout_s)."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((host, port))
    if ready is not None:
        ready.set()
    mav = mavlink.MAVLink(None)
    mav.robust_parsing = False
    msgs, raw, arrivals = [], bytearray(), []
    sock.settimeout(first_timeout_s)
    while True:
        try:
            data = sock.recv(65536)
        except socket.timeout:
            break
        sock.settimeout(idle_s)
        arrivals.append(time.monotonic())
        raw += data
        for m in mav.parse_buffer(data) or []:
            msgs.append(m)
    sock.close()
    return msgs, mav.total_receive_errors, arrivals, bytes(raw)


def summary(msgs, errors, arrivals):
    odo = [m for m in msgs if m.get_type() == "ODOMETRY"]
    lost = 0
    for a, b in zip(odo, odo[1:]):
        lost += (b.get_seq() - a.get_seq() - 1) % 256
    t = [m.time_usec * 1e-6 for m in odo]
    gaps = [b - a for a, b in zip(t, t[1:])]
    wall = [b - a for a, b in zip(arrivals, arrivals[1:])]
    out = {
        "messages": len(odo), "other": len(msgs) - len(odo), "parse_errors": errors, "lost_by_seq": lost,
        "rate_hz": (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else 0.0,
        "max_time_gap_s": max(gaps) if gaps else 0.0, "max_arrival_gap_s": max(wall) if wall else 0.0,
        "not_increasing": sum(1 for g in gaps if g <= 0), "quality_-1": sum(1 for m in odo if m.quality == -1),
        "frames_ok": all(m.frame_id == 20 and m.child_frame_id == 12 for m in odo),
    }
    return odo, out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=14555)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--idle", type=float, default=3.0, help="stop after this long without a message, s")
    ap.add_argument("--first-timeout", type=float, default=60.0)
    ap.add_argument("--csv", help="check against the CSV of the same run")
    ap.add_argument("--save", help="write the received bytes to this file")
    a = ap.parse_args()
    msgs, errors, arrivals, raw = listen(a.port, a.host, a.idle, a.first_timeout)
    odo, s = summary(msgs, errors, arrivals)
    for k, v in s.items():
        print(f"{k:18s} {v:.3f}" if isinstance(v, float) else f"{k:18s} {v}")
    if a.save:
        open(a.save, "wb").write(raw)
    ok = s["messages"] > 0 and s["parse_errors"] == 0 and s["not_increasing"] == 0 and s["frames_ok"]
    if a.csv and not os.path.exists(a.csv):
        print("csv check          FAIL: no CSV at", a.csv, "(did the run start?)")
        ok = False
    elif a.csv:
        sys.path.insert(0, __file__.rsplit("/", 1)[0])
        from check_odometry import compare
        bad = compare(odo, a.csv, errors)
        ok = ok and not bad and s["lost_by_seq"] == 0
        print("csv check         ", "ok" if not bad else f"{len(bad)} problems")
    print("result            ", "ok" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
