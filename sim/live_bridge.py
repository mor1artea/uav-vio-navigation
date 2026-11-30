#!/usr/bin/env python3
"""Live sensor bridge for SITL + Gazebo (started with sim/run_sim.sh) into vio_live --listen.

SITL ONLY, and passive: it never arms, never flies, never sets a parameter. It only asks SITL for
message rates (MAV_CMD_SET_MESSAGE_INTERVAL, not saved, as sim/fly_record.py does) and, if and only if
--forward-odometry is given, passes the ODOMETRY messages of vio_live on to SITL. Fly the drone with
sim/fly_record.py or by hand while this runs (or keep it on the ground).

What it forwards to vio_live (TCP 127.0.0.1, "VS" protocol, include/vio/live.h):
  HIGHRES_IMU (200 Hz)          -> IMU (gyro rad/s, specific force m/s^2, body FRD) and baro (pressure_alt)
  EXTENDED_SYS_STATE (10 Hz)    -> landed state, stamped with the latest FC time
  ATTITUDE_QUATERNION (50 Hz)   -> start reference (attitude only; position 0, velocity 0). In SITL this
                                   attitude comes from the FC estimator, which uses the simulated GPS
                                   and compass: it stands for the compass yaw the real drone starts with.
  /vio/camera (Gazebo)          -> grey images, stamped in the FC clock
All in the FC clock (HIGHRES_IMU.time_usec). Gazebo stamps images in simulation time; the offset
sim - FC is the median of (latest sim time, FC time) pairs over the first --clock-samples IMU messages,
then frozen (a jump in the offset would be a jump in the camera clock). This is the coarse offset of
sim/make_session.py; the remaining few ms (FC loop, gyro filter delay) are left to the filter's online
time offset td (prior 30 ms, filter.td in config/vio.yaml).

With --forward-odometry PORT the bridge listens on 127.0.0.1:PORT (UDP) for vio_live's ODOMETRY
(vio_live --udp 127.0.0.1:PORT) and writes each message unchanged to the SITL link. ArduPilot uses it
only with VISO_TYPE = 1 and EK3_SRCx set to ExternalNav; this bridge changes neither. Sending it is an
interface test; whether EKF3 fuses it is checked in its logs (docs/LINUX_VALIDATION_HANDOFF.md).

Example (SITL + Gazebo running; calibration = any session recorded by fly_record.py in this world):
  build/vio_live --listen 5600 --calibration ~/datasets/sim/line1 --config config/vio.yaml \\
      --config config/replay_sim.yaml --out /tmp/live.csv --udp 127.0.0.1:14660 &
  sim/live_bridge.py --vio-port 5600 --forward-odometry 14660     # forwarding: only if decided

NOT VERIFIED: written without Gazebo or SITL (no GPU machine here); the message handling is tested
offline by tools/test_live_bridge.py with recorded-style messages.
"""

import argparse
import os
import socket
import struct
import sys
import threading
import time

SITL_ADDRESS = "tcp:127.0.0.1:5762"  # SITL's second link (5760 is usually the GCS / fly_record.py)


def rec(kind, payload=b""):
    return b"VS" + bytes([kind, 0]) + struct.pack("<I", len(payload)) + payload


class Bridge:
    """Turns SITL / Gazebo messages into VS records. No I/O here: send(bytes) is given."""

    def __init__(self, send, clock_samples=400):
        self.send = send
        self.lock = threading.Lock()
        self.sim_ns = 0          # latest simulation time seen (ground truth topic)
        self.fc_us = 0           # latest FC time (HIGHRES_IMU)
        self.pairs = []          # sim_ns - fc_us * 1000, until frozen
        self.clock_samples = clock_samples
        self.offset_ns = None    # sim - FC, frozen after clock_samples
        self.counts = {"imu": 0, "baro": 0, "landed": 0, "reference": 0, "image": 0,
                       "image_before_clock": 0, "imu_not_newer": 0}
        self.last_imu_us = -1
        self.send(rec(8, bytes([1 | 2 | 4 | 8])))  # imu, camera, baro, landed

    def on_sim_time(self, sim_ns):
        with self.lock:
            self.sim_ns = sim_ns

    def on_highres_imu(self, m):
        with self.lock:
            if m.time_usec <= self.last_imu_us:
                self.counts["imu_not_newer"] += 1
                return
            self.last_imu_us = m.time_usec
            self.fc_us = m.time_usec
            if self.offset_ns is None and self.sim_ns:
                self.pairs.append(self.sim_ns - m.time_usec * 1000)
                if len(self.pairs) >= self.clock_samples:
                    s = sorted(self.pairs)
                    self.offset_ns = s[len(s) // 2]
            t = m.time_usec * 1000
            self.send(rec(1, struct.pack("<q6d", t, m.xgyro, m.ygyro, m.zgyro, m.xacc, m.yacc, m.zacc)))
            self.counts["imu"] += 1
            # pressure_alt, always used as sim/fly_record.py records it
            self.send(rec(3, struct.pack("<qd", t, m.pressure_alt)))
            self.counts["baro"] += 1

    def on_extended_sys_state(self, m):
        with self.lock:
            if self.fc_us:
                self.send(rec(4, struct.pack("<qi", self.fc_us * 1000, m.landed_state)))
                self.counts["landed"] += 1

    def on_attitude_quaternion(self, m):
        # time_boot_ms of the same FC clock; at ms resolution, which is enough for a start reference.
        with self.lock:
            t = m.time_boot_ms * 1_000_000
            self.send(rec(7, struct.pack("<q10d", t, 0, 0, 0, m.q1, m.q2, m.q3, m.q4, 0, 0, 0)))
            self.counts["reference"] += 1

    def on_image(self, t_sim_ns, height, width, data, channels):
        """data: raw bytes, 1 (grey) or 3 (RGB) channels."""
        with self.lock:
            if self.offset_ns is None:
                self.counts["image_before_clock"] += 1  # no FC time for it yet
                return
            t = t_sim_ns - self.offset_ns
        if channels == 3:
            # The same conversion as sim/fly_record.py, so live and recorded images are identical.
            import cv2
            import numpy as np
            rgb = np.frombuffer(data, np.uint8).reshape(height, width, 3)
            data = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY).tobytes()
        elif channels != 1:
            with self.lock:
                self.counts["image_bad_format"] = self.counts.get("image_bad_format", 0) + 1
            return
        self.send(rec(2, struct.pack("<qii", t, width, height) + data))
        with self.lock:
            self.counts["image"] += 1


def main():
    sys.stdout.reconfigure(line_buffering=True)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--vio-port", type=int, default=5600, help="vio_live --listen port")
    ap.add_argument("--sitl", default=SITL_ADDRESS, help="SITL MAVLink address (tcp:127.0.0.1:... only)")
    ap.add_argument("--clock-samples", type=int, default=400)
    ap.add_argument("--forward-odometry", type=int, default=0,
                    help="UDP port on 127.0.0.1 where vio_live sends ODOMETRY; forwarded to SITL. Off by default")
    ap.add_argument("--duration", type=float, default=0, help="stop after this many seconds (0: Ctrl-C)")
    a = ap.parse_args()
    if not a.sitl.startswith("tcp:127.0.0.1:") and not a.sitl.startswith("udp:127.0.0.1:"):
        sys.exit("error: SITL on this computer only (tcp:127.0.0.1:PORT)")

    os.environ.setdefault("MAVLINK20", "1")
    from pymavlink import mavutil
    try:
        from gz.msgs10.image_pb2 import Image
        from gz.msgs10.odometry_pb2 import Odometry
        from gz.transport13 import Node
    except ImportError as e:
        sys.exit(f"error: Gazebo Harmonic Python packages not found ({e}). Run sim/setup.sh")

    vio = socket.create_connection(("127.0.0.1", a.vio_port), timeout=10)
    vio.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    send_lock = threading.Lock()

    def send(b):
        with send_lock:
            vio.sendall(b)

    bridge = Bridge(send, a.clock_samples)
    link = mavutil.mavlink_connection(a.sitl, source_system=254)
    print("waiting for SITL")
    if link.wait_heartbeat(timeout=30) is None:
        sys.exit("error: no heartbeat from SITL")
    link.mav.param_request_read_send(link.target_system, link.target_component, b"SIM_SPEEDUP", -1)
    end = time.monotonic() + 5
    while True:
        m = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if m is not None and m.param_id == "SIM_SPEEDUP":
            break
        if time.monotonic() > end:
            sys.exit("error: no SIM_SPEEDUP parameter. This is not SITL; stopping without sending anything")
    for msg, hz in ((mavutil.mavlink.MAVLINK_MSG_ID_HIGHRES_IMU, 200),
                    (mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 10),
                    (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE_QUATERNION, 50)):
        link.mav.command_long_send(link.target_system, link.target_component,
                                   mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg, 1e6 / hz, 0, 0, 0, 0, 0)

    node = Node()

    def on_truth(m):
        bridge.on_sim_time(m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nsec)

    def on_image(m):
        t = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nsec
        ch = len(m.data) // max(1, m.width * m.height)
        bridge.on_image(t, m.height, m.width, bytes(m.data), ch)

    if not node.subscribe(Odometry, "/vio/truth", on_truth) or not node.subscribe(Image, "/vio/camera", on_image):
        sys.exit("error: cannot subscribe to the Gazebo topics")

    fwd = None
    n_fwd = 0
    if a.forward_odometry:
        fwd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        fwd.bind(("127.0.0.1", a.forward_odometry))
        fwd.setblocking(False)
        print(f"forwarding ODOMETRY from 127.0.0.1:{a.forward_odometry} to SITL")

    t0 = time.monotonic()
    last_print = t0
    try:
        while a.duration <= 0 or time.monotonic() - t0 < a.duration:
            m = link.recv_match(blocking=True, timeout=0.02)
            while m is not None:
                k = m.get_type()
                if k == "HIGHRES_IMU":
                    bridge.on_highres_imu(m)
                elif k == "EXTENDED_SYS_STATE":
                    bridge.on_extended_sys_state(m)
                elif k == "ATTITUDE_QUATERNION":
                    bridge.on_attitude_quaternion(m)
                m = link.recv_match(blocking=False)
            while fwd is not None:
                try:
                    data = fwd.recv(65536)
                except BlockingIOError:
                    break
                link.write(data)  # the bytes as vio_live made them (sysid / compid of vio_live)
                n_fwd += 1
            if time.monotonic() - last_print > 5:
                last_print = time.monotonic()
                off = "not yet" if bridge.offset_ns is None else f"{bridge.offset_ns * 1e-9:.4f} s"
                print(f"sent {bridge.counts}, clock offset {off}, forwarded {n_fwd}")
    except KeyboardInterrupt:
        pass
    finally:
        try:
            send(rec(5))
        except OSError:
            pass
        vio.close()
        print(f"done: {bridge.counts}, forwarded {n_fwd}")


if __name__ == "__main__":
    main()
