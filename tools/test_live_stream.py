#!/usr/bin/env python3
"""CTest live_stream: the live application against the replay, on a synthetic session with baro.
  1. vio_live --session (two source threads, unpaced) gives the CSV of vio_replay (all columns but ms_*);
  2. vio_live --listen + tools/stream_session.py over TCP loopback (unpaced) gives the same CSV;
  3. the same at 4x real time (the stream is paced, vio_live waits for data as it comes);
  4. SIGINT during a real-time run: vio_live stops within 2 s, exit code 0, the CSV is complete up to
     the stop (every row well formed, times increasing).

usage: test_live_stream.py <build dir> <repo dir>
"""
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time

import numpy as np

build, repo = sys.argv[1], sys.argv[2]
fails = 0


def check(ok, what, value=""):
    global fails
    print(("ok   " if ok else "FAIL ") + f"{what:66s} {value}")
    fails += not ok


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def table(path):
    with open(path) as f:
        head = f.readline().lstrip("#").strip().split(",")
    data = np.genfromtxt(path, delimiter=",", skip_header=1, ndmin=2)
    return head, data


def identical(a, b):
    ha, A = table(a)
    hb, B = table(b)
    if ha != hb or A.shape != B.shape or len(A) == 0:
        return False, f"header or shape {A.shape} {B.shape}"
    keep = [i for i, k in enumerate(ha) if not k.startswith("ms_")]
    x, y = A[:, keep], B[:, keep]
    d = ~((x == y) | (np.isnan(x) & np.isnan(y)))
    return not d.any(), f"{len(A)} rows" if not d.any() else f"{int(d.any(1).sum())} rows differ"


with tempfile.TemporaryDirectory() as tmp:
    ses = os.path.join(tmp, "fig8")
    subprocess.run([sys.executable, os.path.join(repo, "tools", "gen_synthetic.py"), ses, "--scenario", "figure8",
                    "--duration", "20", "--baro", "--seed", "5", "--force"], check=True, capture_output=True)
    cfg = ["--config", os.path.join(repo, "config", "vio.yaml"), "--config", os.path.join(repo, "config", "replay_synthetic.yaml")]
    replay, live = os.path.join(build, "vio_replay"), os.path.join(build, "vio_live")
    stream = [sys.executable, os.path.join(repo, "tools", "stream_session.py"), ses]

    ref = os.path.join(tmp, "replay.csv")
    subprocess.run([replay, ses, "--mode", "vio", "--out", ref] + cfg, check=True, capture_output=True)

    out = os.path.join(tmp, "session.csv")
    r = subprocess.run([live, "--session", ses, "--pace", "none", "--out", out] + cfg, capture_output=True, text=True)
    ok, info = identical(ref, out) if r.returncode == 0 else (False, r.stderr[-300:])
    check(ok, "vio_live --session (unpaced) == vio_replay", info)

    for pace, name in ((0, "unpaced"), (4, "4x real time")):
        port = free_port()
        out = os.path.join(tmp, f"listen{pace}.csv")
        p = subprocess.Popen([live, "--listen", str(port), "--calibration", ses, "--out", out] + cfg,
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        s = subprocess.run(stream + ["--port", str(port), "--pace", str(pace)], capture_output=True, text=True)
        try:
            so, se = p.communicate(timeout=120)
        except subprocess.TimeoutExpired:
            p.kill()
            so, se = p.communicate()
        ok, info = identical(ref, out) if p.returncode == 0 and s.returncode == 0 else (False, (se + s.stderr)[-300:])
        check(ok, f"stream_session -> vio_live --listen ({name}) == vio_replay", info)

    out = os.path.join(tmp, "sigint.csv")
    p = subprocess.Popen([live, "--session", ses, "--pace", "realtime", "--out", out] + cfg,
                         stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    time.sleep(4)
    t0 = time.monotonic()
    p.send_signal(signal.SIGINT)
    try:
        so, se = p.communicate(timeout=10)
        dt = time.monotonic() - t0
    except subprocess.TimeoutExpired:
        p.kill()
        so, se = p.communicate()
        dt = 99
    h, data = table(out) if os.path.exists(out) else ([], np.zeros((0, 1)))
    t = data[:, 0] if len(data) else np.array([])
    # The session is 20 s; at 4 s the run is well before its end (frames up to about 4 s).
    ok = p.returncode == 0 and dt < 2 and 10 < len(data) and np.all(np.diff(t) > 0) and (t[-1] - t[0]) * 1e-9 < 8
    check(ok, "SIGINT during a real-time run: stops < 2 s, exit 0, CSV well formed",
          f"{dt:.2f} s, rc {p.returncode}, {len(data)} rows")

sys.exit(1 if fails else 0)
