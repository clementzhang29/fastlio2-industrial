"""Check the archived OTIS gate and recompute public stationary-window statistics."""

import csv
import math
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from otis_localization.localization_mode_core import (  # noqa: E402
    LocalizationModeManager,
    source_timestamp_error,
)


class LocalizationChecks(unittest.TestCase):
    def test_source_timestamp_validation(self):
        self.assertIsNone(source_timestamp_error(99.9, 100.0))
        for stamp in (0.0, 98.0, 101.0, math.nan):
            with self.subTest(stamp=stamp):
                self.assertIsNotNone(source_timestamp_error(stamp, 100.0))

    def test_prebuilt_gate_waits_and_expires(self):
        clock = [10.0]
        with tempfile.TemporaryDirectory() as directory:
            map_file = Path(directory) / "placeholder.pcd"
            map_file.touch()
            gate = LocalizationModeManager(
                mode="localization", map_path=str(map_file), stable_frames=3,
                pose_timeout_s=0.5, clock=lambda: clock[0],
            )
            self.assertFalse(gate.on_pose(0, 0, 0, 0).publish)
            self.assertTrue(gate.on_map_loaded(True)[0])
            for expected in (False, False, True):
                clock[0] += 0.1
                self.assertEqual(gate.on_pose(0, 0, 0, 0).publish, expected)
            clock[0] += 0.6
            self.assertFalse(gate.tick().publish)

    def test_stationary_windows(self):
        for key, count, expected in (("a", 15, 0.0528833), ("b", 8, 0.03624995)):
            with self.subTest(window=key):
                with (ROOT / "data" / f"stationary-{key}.csv").open(newline="") as data:
                    rows = list(csv.DictReader(data))
                z_m = [float(row["external_z_m"]) for row in rows]
                self.assertEqual(len(z_m), count)
                self.assertTrue(all(math.isfinite(value) for value in z_m))
                span = max(z_m) - min(z_m)
                self.assertAlmostEqual(span, expected, places=7)
                print(f"Window {key}: {count} snapshots, Z peak-to-peak {span:.5f} m")


if __name__ == "__main__":
    unittest.main(verbosity=2)
