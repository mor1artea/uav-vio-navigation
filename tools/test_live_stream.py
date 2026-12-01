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
import subprocess
import sys
import tempfile
import time

from pathlib import Path

from compare_trajectory import identical, read_trajectory
from offline_live import require_parity, run_tcp

build, repo = sys.argv[1], sys.argv[2]
fails = 0


def check(ok, what, value=""):
    global fails
    print(("ok   " if ok else "FAIL ") + f"{what:66s} {value}")
    fails += not ok


with tempfile.TemporaryDirectory() as tmp:
    ses = os.path.join(tmp, "fig8")
    subprocess.run([sys.executable, os.path.join(repo, "tools", "gen_synthetic.py"), ses, "--scenario", "figure8",
                    "--duration", "20", "--baro", "--seed", "5", "--force"], check=True, capture_output=True, timeout=60)
    cfg = ["--config", os.path.join(repo, "config", "vio.yaml"), "--config", os.path.join(repo, "config", "replay_synthetic.yaml")]
    replay, live = os.path.join(build, "vio_replay"), os.path.join(build, "vio_live")
    stream = [sys.executable, os.path.join(repo, "tools", "stream_session.py"), ses]

    ref = os.path.join(tmp, "replay.csv")
    subprocess.run([replay, ses, "--mode", "vio", "--out", ref] + cfg, check=True, capture_output=True, timeout=60)

    out = os.path.join(tmp, "session.csv")
    r = subprocess.run([live, "--session", ses, "--pace", "none", "--out", out] + cfg, capture_output=True, text=True, timeout=60)
    ok, info = identical(ref, out) if r.returncode == 0 else (False, r.stderr[-300:])
    check(ok, "vio_live --session (unpaced) == vio_replay", info)

    for pace, name in ((0, "unpaced"), (4, "4x real time")):
        out = os.path.join(tmp, f"listen{pace}.csv")
        try:
            run_tcp([live, "--listen", "0", "--calibration", ses, "--out", out] + cfg,
                    stream + ["--pace", str(pace)], Path(tmp) / f"listen{pace}.log",
                    Path(tmp) / f"sender{pace}.log", timeout=90)
            info = require_parity(ref, out)
        except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
            check(False, f"TCP {name}", str(exc))
        else:
            check(True, f"stream_session -> vio_live --listen ({name}) == vio_replay", info)

    for case in ("no sender", "empty EOF", "incomplete session"):
        out = os.path.join(tmp, case + ".csv")
        log = Path(tmp) / (case + ".log")
        send_log = Path(tmp) / (case + "-send.log")
        if case == "no sender":
            sender = None
            expected = subprocess.TimeoutExpired
        else:
            script = (
                "import socket,sys; sys.path.insert(0,sys.argv[2]); from stream_session import load; "
                "s=socket.create_connection(('127.0.0.1',int(sys.argv[-1])),timeout=2); "
                "events,refs=load(sys.argv[1]) if sys.argv[1] else ([],[]); "
                "subset=events[:len(events)//2]; "
                "s.sendall(b''.join(refs)+b''.join(e[2] for e in subset)); s.close(); "
                "print(f'sent {len(subset)} records and {len(refs)} references')"
            )
            sender = [sys.executable, "-c", script, ses if case == "incomplete session" else "", os.path.join(repo, "tools")]
            expected = RuntimeError
        t0 = time.monotonic()
        try:
            run_tcp([live, "--listen", "0", "--calibration", ses, "--out", out] + cfg,
                    sender, log, send_log, timeout=2 if sender is None else 15)
            require_parity(ref, out)
        except expected as exc:
            detail = str(exc)
            if case == "incomplete session":
                _, partial = read_trajectory(out)
                check(0 < len(partial) < len(read_trajectory(ref)[1]) and "row counts differ" in detail,
                      "TCP accepts no incomplete session", detail)
            else:
                check(True, f"TCP rejects {case}", detail)
        else:
            check(False, f"TCP rejects {case}", "unexpected success")
        check(time.monotonic() - t0 < (5 if sender is None else 18), f"TCP {case} finishes within deadline")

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
    _, data = read_trajectory(out)
    # The parser already checks that every row is well formed and times increase.
    ok = p.returncode == 0 and dt < 2 and len(data) > 10 and (data[-1][0] - data[0][0]) * 1e-9 < 8
    check(ok, "SIGINT during a real-time run: stops < 2 s, exit 0, CSV well formed",
          f"{dt:.2f} s, rc {p.returncode}, {len(data)} rows")

sys.exit(1 if fails else 0)
