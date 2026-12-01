#!/usr/bin/env python3
"""Supervise offline vio_live over loopback UDP or TCP and compare with a replay CSV."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import re
import socket
import subprocess
import sys
import threading
import time

from compare_trajectory import identical


def remaining(deadline):
    return max(0, deadline - time.monotonic())


def run_tcp(listener, sender, log, sender_log, timeout):
    """Pass the listener's actual bound port to the sender; require its full send to succeed."""
    deadline = time.monotonic() + timeout
    with log.open("w") as output, log.open() as startup, sender_log.open("w") as send_output:
        with subprocess.Popen(listener, stdout=output, stderr=subprocess.STDOUT) as process:
            try:
                port = None
                while remaining(deadline) and process.poll() is None:
                    match = re.search(r"listen\s+127\.0\.0\.1:(\d+)", startup.read())
                    if match:
                        port = match[1]
                        break
                    time.sleep(0.01)
                if port is None:
                    raise RuntimeError("TCP listener did not announce readiness")
                if sender is not None:
                    subprocess.run([*sender, "--port", port], stdout=send_output,
                                   stderr=subprocess.STDOUT, check=True, timeout=remaining(deadline))
                if process.wait(timeout=remaining(deadline)):
                    raise RuntimeError("TCP listener exited unsuccessfully")
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=5)

    with sender_log.open() as source:
        sent = re.search(r"^sent (\d+) records and \d+ references$", source.read(), re.MULTILINE)
    with log.open() as source:
        received = re.search(r"^input\s+IMU (\d+), frames (\d+), baro (\d+), landed (\d+)$",
                             source.read(), re.MULTILINE)
    if not sent or not received or int(sent[1]) == 0 or int(sent[1]) != sum(map(int, received.groups())):
        raise RuntimeError("TCP input count does not match the successfully completed sender")


def run_udp(producer, csv, log, listener_log, timeout, drain=0.5):
    """Bind before starting the producer and compare only after it exits and the socket drains."""
    from check_odometry import compare
    from odometry_listener import receive, summary

    done = threading.Event()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
        with ThreadPoolExecutor(max_workers=1) as pool:
            receiver = pool.submit(receive, sock, drain, timeout, timeout + drain + 1, done)
            try:
                with log.open("w") as output:
                    subprocess.run([*producer, "--udp", f"127.0.0.1:{port}"], stdout=output,
                                   stderr=subprocess.STDOUT, check=True, timeout=timeout)
            finally:
                done.set()
            msgs, errors, arrivals, _ = receiver.result(timeout=drain + 2)

    odo, stats = summary(msgs, errors, arrivals)
    with listener_log.open("w") as output:
        for name, value in stats.items():
            print(f"{name:18s} {value}", file=output)
        bad = compare(odo, csv, errors)
        ok = (stats["messages"] > 0 and stats["other"] == 0 and stats["lost_by_seq"] == 0
              and stats["not_increasing"] == 0 and stats["frames_ok"] and not bad)
        for problem in bad[:20]:
            print(f"csv check FAIL: {problem}", file=output)
        print(f"result {'ok' if ok else 'FAIL'}", file=output)
    if not ok:
        raise RuntimeError(f"UDP/CSV validation failed. See {listener_log}")
    return stats, arrivals


def require_parity(reference, output):
    ok, detail = identical(reference, output)
    if not ok:
        raise RuntimeError(f"trajectory comparison failed: {detail}")
    return detail


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("transport", choices=("tcp", "udp"))
    ap.add_argument("session")
    ap.add_argument("--live", required=True)
    ap.add_argument("--reference", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--config", action="append", default=[])
    ap.add_argument("--pace", type=float, default=1)
    ap.add_argument("--timeout", type=float, default=300, help="producer/session deadline in seconds")
    a = ap.parse_args()
    if not 0 < a.timeout < float("inf") or not 0 <= a.pace < float("inf"):
        ap.error("timeout must be positive and finite and pace must be nonnegative and finite")
    log = a.out.with_suffix(".log")
    peer_log = a.out.with_suffix(f".{a.transport}.log")
    paths = [a.reference, a.out, log, peer_log]
    if len({p.resolve() for p in paths}) != len(paths):
        ap.error("reference, candidate and logs must be distinct files")
    # Refuse to accept stale output or overwrite earlier validation evidence.
    if any(p.exists() for p in paths[1:]):
        ap.error("candidate/log already exists; choose a fresh --out")
    common = [a.live, "--out", str(a.out)]
    for config in a.config:
        common += ["--config", config]
    try:
        if a.transport == "tcp":
            sender = [sys.executable, str(Path(__file__).with_name("stream_session.py")), a.session,
                      "--pace", str(a.pace)]
            run_tcp(common + ["--listen", "0", "--calibration", a.session], sender, log, peer_log, a.timeout)
        else:
            pace = "none" if a.pace == 0 else "realtime" if a.pace == 1 else str(a.pace)
            run_udp(common + ["--session", a.session, "--pace", pace], a.out, log, peer_log, a.timeout)
        print(f"identical: {require_parity(a.reference, a.out)}")
    except (OSError, RuntimeError, ImportError, subprocess.SubprocessError) as exc:
        print(f"FAIL: {exc} (logs: {log}, {peer_log})", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
