"""Offline regression tests for clock alignment and refusal before writing a session."""
import csv
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

from make_session import OffsetUnidentifiable, RotationMismatch, clock_offset


class AlignmentTest(unittest.TestCase):
    @staticmethod
    def signals(amplitude=1.0):
        t = np.arange(1400, dtype=np.int64) * 5_000_000
        seconds = t * 1e-9
        theta = amplitude * (0.4 * np.sin(seconds) + 0.2 * np.sin(2.7 * seconds))
        c, s = np.cos(theta), np.sin(theta)
        R = np.repeat(np.eye(3)[None], len(t), axis=0)
        R[:, 0, 0] = R[:, 1, 1] = c
        R[:, 0, 1], R[:, 1, 0] = -s, s
        gyro = np.zeros((len(t), 3))
        gyro[:, 2] = amplitude * (0.4 * np.cos(seconds) + 0.54 * np.cos(2.7 * seconds))
        fc = t // 1000 - 123_456
        return t, R, fc, gyro, fc, t

    def test_positive_control(self):
        offset, score = clock_offset(*self.signals())
        self.assertLess(abs(offset - 123_456_000), 1_000_000)
        self.assertGreater(score, 0.99)

    def test_constant_and_near_degenerate_reference(self):
        for scale in (0, 1e-10):
            with self.subTest(scale=scale):
                values = list(self.signals(scale))
                values[3] = self.signals()[3]
                with self.assertRaisesRegex(OffsetUnidentifiable, "ground truth"):
                    clock_offset(*values)

    def test_constant_gyro(self):
        values = list(self.signals())
        values[3][:] = 0.01
        with self.assertRaisesRegex(OffsetUnidentifiable, "gyroscope"):
            clock_offset(*values)

    def test_insufficient_samples_and_overlap(self):
        with self.assertRaisesRegex(OffsetUnidentifiable, "insufficient samples"):
            clock_offset(*(x[:4] for x in self.signals()))
        values = self.signals()
        with self.assertRaisesRegex(OffsetUnidentifiable, "common time interval"):
            clock_offset(*values[:-1], values[-1] + 100_000_000_000)

    def test_non_finite(self):
        for bad in (np.nan, np.inf):
            with self.subTest(bad=bad):
                values = self.signals()
                values[3][20, 0] = bad
                with self.assertRaisesRegex(ValueError, "non-finite"):
                    clock_offset(*values)

    def test_flat_objective_with_both_signals_nonconstant(self):
        values = self.signals()
        gyro = values[3]
        gyro[:, 0], gyro[:, 2] = gyro[:, 2].copy(), 0
        with self.assertRaisesRegex(OffsetUnidentifiable, "flat correlation objective"):
            clock_offset(*values)

    def test_contradictory_signals(self):
        values = self.signals()
        values[3][:] *= -1
        with self.assertRaisesRegex(RotationMismatch, "inconsistent rotational signals"):
            clock_offset(*values)

    def test_rejection_preserves_inputs_and_creates_no_session(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            raw = root / "raw"
            raw.mkdir()
            t, _, fc, gyro, _, _ = self.signals()
            records = {
                "truth": ((ns, 0, 0, 0, 1, 0, 0, 0) for ns in t),
                "imu": ((us, *rates, 0, 0, -9.8) for us, rates in zip(fc, gyro)),
                "clock": zip(fc, t),
                "baro": [],
                "landed": [],
            }
            for name, rows in records.items():
                with (raw / f"{name}.csv").open("w", newline="") as file:
                    csv.writer(file).writerows(rows)
            original = {p: p.read_bytes() for p in raw.iterdir()}
            tool = Path(__file__).with_name("make_session.py")
            result = subprocess.run([sys.executable, str(tool), tmp], capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 1)
            self.assertIn("clock offset unidentifiable", result.stderr)
            self.assertEqual(list(root.iterdir()), [raw])
            self.assertEqual({p: p.read_bytes() for p in raw.iterdir()}, original)


if __name__ == "__main__":
    unittest.main(verbosity=2)
