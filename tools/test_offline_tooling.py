"""Regression tests for strict trajectory comparison and supervised UDP."""
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import threading
import unittest

from compare_trajectory import identical
from offline_live import run_udp

try:
    from pymavlink.dialects.v20 import common as mavlink
except ImportError:
    mavlink = None


class TrajectoryTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.a, self.b = (Path(tmp.name) / name for name in ("a.csv", "b.csv"))

    def pair(self, a, b):
        self.a.write_text(a)
        self.b.write_text(b)
        return identical(self.a, self.b)

    def test_reordered_columns(self):
        self.assertFalse(self.pair("#timestamp [ns],x,y\n1,2,3\n", "#timestamp [ns],y,x\n1,2,3\n")[0])

    def test_integer_nanoseconds_beyond_float_precision(self):
        h = "#timestamp [ns],x\n"
        self.assertFalse(self.pair(h + "1403636579763555999,2\n", h + "1403636579763556000,2\n")[0])

    def test_malformed_values(self):
        h = "#timestamp [ns],x,ms_time\n"
        for bad in ("1,garbage,2\n", "1,,2\n", "1,nan,garbage\n", "1,nan\n", "1.0,nan,2\n"):
            with self.subTest(bad=bad):
                self.assertFalse(self.pair(h + "1,nan,1\n", h + bad)[0])

    def test_valid_nan_and_runtime_timings(self):
        h = "#timestamp [ns],x,ms_time\n"
        self.assertEqual(self.pair(h + "1,nan,1\n", h + "1,NaN,2\n"), (True, "1 rows"))
        self.assertFalse(self.pair(h + "1,nan,1\n", h + "1,2,1\n")[0])

    def test_zero_poses_and_exit_status(self):
        h = "#timestamp [ns],x\n"
        self.assertFalse(self.pair(h, h)[0])
        r = subprocess.run([sys.executable, str(Path(__file__).with_name("compare_trajectory.py")),
                            str(self.a), str(self.b)], capture_output=True, text=True, timeout=5)
        self.assertEqual(r.returncode, 1)
        self.assertIn("zero poses", r.stdout)


@unittest.skipUnless(mavlink is not None, "requires pymavlink")
class ListenerTests(unittest.TestCase):
    @staticmethod
    def packet():
        return mavlink.MAVLink_odometry_message(
            1403636579763555, 20, 12, 1, 2, 3, [1, 0, 0, 0],
            0, 0, 0, 0, 0, 0, [0] * 21, [0] * 21, estimator_type=3).pack(mavlink.MAVLink(None, srcComponent=197))

    def test_first_packet_and_delayed_csv_close(self):
        columns = ["#timestamp [ns]", "p_x", "p_y", "p_z", "q_w", "q_x", "q_y", "q_z", "v_x", "v_y", "v_z"]
        columns += [f"Cpose_{i}{j}" for i in range(6) for j in range(i, 6)]
        row = [1403636579763555999, 1, 2, 3, 1, 0, 0, 0, 0, 0, 0] + [0] * 21
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "output.csv"
            script = (
                "import pathlib,socket,sys,time; "
                "s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); "
                "s.sendto(bytes.fromhex(sys.argv[1]),('127.0.0.1',int(sys.argv[-1].split(':')[-1]))); "
                "p=pathlib.Path(sys.argv[2]); p.write_text(sys.argv[3]); "
                "time.sleep(0.4); p.write_text(sys.argv[3]+sys.argv[4]); s.close()"
            )
            command = [sys.executable, "-c", script, self.packet().hex(), str(path), ",".join(columns) + "\n",
                       ",".join(map(str, row)) + "\n"]
            stats, _ = run_udp(command, path, Path(tmp) / "producer.log", Path(tmp) / "listener.log",
                               timeout=5, drain=0.1)
            self.assertEqual(stats["messages"], 1)

    def test_continuous_packets_hit_absolute_deadline(self):
        from odometry_listener import receive

        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver, socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM) as sender:
            receiver.bind(("127.0.0.1", 0))
            address = receiver.getsockname()
            ended = threading.Event()
            packet = self.packet()

            def send():
                while not ended.is_set():
                    sender.sendto(packet, address)
                    ended.wait(0.01)

            thread = threading.Thread(target=send, daemon=True)
            thread.start()
            try:
                with self.assertRaisesRegex(TimeoutError, "total deadline"):
                    receive(receiver, idle_s=1, first_timeout_s=1, max_s=0.2)
            finally:
                ended.set()
                thread.join(timeout=1)

    def test_producer_failure_is_not_hidden(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            with self.assertRaises(subprocess.CalledProcessError):
                run_udp([sys.executable, "-c", "raise SystemExit(7)"], path / "out.csv",
                        path / "run.log", path / "listener.log", timeout=2, drain=0.1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
