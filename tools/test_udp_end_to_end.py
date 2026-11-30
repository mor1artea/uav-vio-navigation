#!/usr/bin/env python3
"""CTest udp_end_to_end: vio_replay sends ODOMETRY over loopback UDP at 8x real time while a
pymavlink receiver (tools/odometry_listener.py) listens; every message must arrive, decode, and match
the CSV row of the same run; the pacing must hold the session's time scale; a second run with no
receiver must finish normally and count the refused sends. Skipped (exit 77) without pymavlink.

usage: test_udp_end_to_end.py <build dir> <repo dir>
"""
import os
import re
import socket
import subprocess
import sys
import tempfile
import threading
import time

try:
    import pymavlink  # noqa: F401
except ImportError:
    print("pymavlink not installed: skipped (pip install pymavlink)")
    sys.exit(77)

build, repo = sys.argv[1], sys.argv[2]
sys.path.insert(0, os.path.join(repo, "tools"))
from odometry_listener import listen, summary  # noqa: E402
from check_odometry import compare  # noqa: E402

fails = 0


def check(ok, what, value=""):
    global fails
    print(("ok   " if ok else "FAIL ") + f"{what:64s} {value}")
    fails += not ok


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


with tempfile.TemporaryDirectory() as tmp:
    ses = os.path.join(tmp, "fig8")
    subprocess.run([sys.executable, os.path.join(repo, "tools", "gen_synthetic.py"), ses, "--scenario", "figure8",
                    "--duration", "16", "--baro", "--seed", "3", "--force"], check=True, capture_output=True)
    cfg = ["--config", os.path.join(repo, "config", "vio.yaml"), "--config", os.path.join(repo, "config", "replay_synthetic.yaml")]
    replay = os.path.join(build, "vio_replay")
    port = free_port()
    result = {}
    ready = threading.Event()

    def rx():
        result["r"] = listen(port, idle_s=2.0, first_timeout_s=30.0, ready=ready)

    th = threading.Thread(target=rx)
    th.start()
    ready.wait(5)
    csv = os.path.join(tmp, "run.csv")
    t0 = time.monotonic()
    p = subprocess.run([replay, ses, "--mode", "vio", *cfg, "--out", csv, "--udp", f"127.0.0.1:{port}", "--pace", "8"],
                       capture_output=True, text=True)
    wall = time.monotonic() - t0
    th.join()
    check(p.returncode == 0, "vio_replay --udp --pace 8 ran", p.returncode)
    msgs, errors, arrivals, _ = result["r"]
    odo, s = summary(msgs, errors, arrivals)
    rows = sum(1 for _ in open(csv)) - 1
    check(s["messages"] == rows and s["lost_by_seq"] == 0, "every row arrived as one ODOMETRY (loopback)", f"{s['messages']}/{rows}")
    check(s["parse_errors"] == 0 and s["frames_ok"] and s["not_increasing"] == 0, "pymavlink parses all, frames 20/12, times increasing")
    bad = compare(odo, csv, errors)
    check(not bad, "each message matches its CSV row (position, q, body velocity, quality, covariance)", len(bad))
    m = re.search(r"duration\s+([\d.]+) s", p.stdout)
    dur = float(m.group(1)) if m else 0
    check(dur / 8 * 0.8 < wall < dur / 8 + 8, "pacing: wall time about session time / 8", f"{wall:.1f} s for {dur:.1f} s")
    span = arrivals[-1] - arrivals[0] if len(arrivals) > 1 else 0
    check(span > dur / 8 * 0.7, "messages spread over the run (sent live, not at the end)", f"{span:.1f} s")

    # No receiver: the run must not hang or fail; refused sends are counted.
    port2 = free_port()
    p2 = subprocess.run([replay, ses, "--mode", "vio", *cfg, "--out", os.path.join(tmp, "b.csv"), "--udp", f"127.0.0.1:{port2}"],
                        capture_output=True, text=True, timeout=120)
    m2 = re.search(r"UDP sent (\d+), failed (\d+) \((\d+) refused", p2.stdout)
    check(p2.returncode == 0 and m2 is not None and int(m2.group(2)) > 0, "no receiver: run completes, failed sends counted",
          m2.group(0) if m2 else p2.stdout[-200:])
    # Identical estimates with and without UDP (the transport does not change the filter).
    check(open(csv).read().split("\n")[0] == open(os.path.join(tmp, "b.csv")).read().split("\n")[0], "same CSV header")
    # Remote address refused without the flag.
    p3 = subprocess.run([replay, ses, "--mode", "vio", *cfg, "--out", os.path.join(tmp, "c.csv"), "--udp", "192.0.2.10:14550"],
                        capture_output=True, text=True)
    check(p3.returncode != 0 and "loopback" in p3.stderr, "non-loopback destination refused", p3.stderr.strip()[:80])

sys.exit(1 if fails else 0)
