#!/usr/bin/env python3
"""CTest live_bridge: the message handling of sim/live_bridge.py without SITL or Gazebo. Fake
HIGHRES_IMU / EXTENDED_SYS_STATE / ATTITUDE_QUATERNION messages and images go in; the VS records that
come out are decoded and checked: stream declaration first, IMU and baro in the FC clock, landed state
with the latest FC time, attitude references, the clock offset (median, then frozen), images stamped
sim time - offset, images before the offset dropped, RGB turned grey as sim/fly_record.py does, IMU
messages that are not newer dropped."""
import os
import struct
import sys
from types import SimpleNamespace as NS

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim"))
from live_bridge import Bridge  # noqa: E402

fails = 0


def check(ok, what, value=""):
    global fails
    print(("ok   " if ok else "FAIL ") + f"{what:62s} {value}")
    fails += not ok


def decode(buf):
    out, at = [], 0
    while at < len(buf):
        assert buf[at:at + 2] == b"VS"
        kind = buf[at + 2]
        n = struct.unpack_from("<I", buf, at + 4)[0]
        out.append((kind, buf[at + 8:at + 8 + n]))
        at += 8 + n
    return out


sent = bytearray()
b = Bridge(lambda x: sent.extend(x), clock_samples=5)
OFFSET = 7_123_456_789  # sim - FC, ns
imu = lambda t_us: NS(time_usec=t_us, xgyro=0.1, ygyro=-0.2, zgyro=0.3, xacc=0.5, yacc=-0.1, zacc=-9.8,
                      pressure_alt=12.5, fields_updated=0xFFFF)
b.on_image(OFFSET + 1_000_000, 2, 3, bytes(6), 1)          # before any clock pair: dropped
for k in range(8):
    t_us = 1_000_000 + k * 5000
    b.on_sim_time(t_us * 1000 + OFFSET + (k % 3) * 1000)     # sim time a little after, jitter
    b.on_highres_imu(imu(t_us))
b.on_highres_imu(imu(1_000_000 + 7 * 5000))                 # repeated: dropped
b.on_extended_sys_state(NS(landed_state=1))
b.on_attitude_quaternion(NS(time_boot_ms=1000, q1=1.0, q2=0.0, q3=0.0, q4=0.0))
rgb = bytes([255, 0, 0, 0, 255, 0, 0, 0, 255, 10, 20, 30, 40, 50, 60, 70, 80, 90])  # 2 x 3 RGB
b.on_image(OFFSET + 1_100_000_000, 2, 3, rgb, 3)
recs = decode(bytes(sent))
kinds = [k for k, _ in recs]
check(kinds[0] == 8 and recs[0][1] == bytes([15]), "stream declaration first: imu, camera, baro, landed")
imus = [struct.unpack("<q6d", p) for k, p in recs if k == 1]
check(len(imus) == 8 and imus[0][0] == 1_000_000_000 and imus[0][1:] == (0.1, -0.2, 0.3, 0.5, -0.1, -9.8),
      "IMU: FC time in ns, gyro then accel", len(imus))
check(b.counts["imu_not_newer"] == 1, "repeated IMU time dropped")
baro = [struct.unpack("<qd", p) for k, p in recs if k == 3]
check(len(baro) == 8 and baro[0] == (1_000_000_000, 12.5), "baro from pressure_alt, same time")
landed = [struct.unpack("<qi", p) for k, p in recs if k == 4]
check(landed == [(1_035_000_000, 1)], "landed state with the latest FC time")
ref = [struct.unpack("<q10d", p) for k, p in recs if k == 7]
check(len(ref) == 1 and ref[0][0] == 1_000_000_000 and ref[0][4:8] == (1.0, 0.0, 0.0, 0.0), "attitude reference w x y z")
check(b.offset_ns == OFFSET + 1000, "clock offset: median of the first pairs, then frozen", b.offset_ns)
img = [p for k, p in recs if k == 2]
t, w, h = struct.unpack_from("<qii", img[0]) if img else (0, 0, 0)
check(len(img) == 1 and b.counts["image_before_clock"] == 1, "image before the clock offset dropped, later one sent")
check(t == 1_100_000_000 - 1000 and (w, h) == (3, 2), "image stamped sim time - offset (FC clock)", t)
try:
    import cv2
    import numpy as np
    want = cv2.cvtColor(np.frombuffer(rgb, np.uint8).reshape(2, 3, 3), cv2.COLOR_RGB2GRAY).tobytes()
    check(img[0][16:] == want, "RGB converted as fly_record.py does (cv2 RGB2GRAY)")
except ImportError:
    print("skip RGB check (no cv2)")
sys.exit(1 if fails else 0)
