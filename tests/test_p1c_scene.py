import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

try:
    import numpy as np
except ImportError:
    np = None


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "p1c" / "analyze_scene.py"


def translate(frame, dx, dy):
    height, width = frame.shape
    translated = np.full_like(frame, 127)
    left, right = max(0, -dx), min(width, width - dx)
    top, bottom = max(0, -dy), min(height, height - dy)
    translated[top + dy:bottom + dy, left + dx:right + dx] = frame[top:bottom, left:right]
    return translated


@unittest.skipIf(np is None, "scene analysis requires NumPy")
class SceneAnalysisTest(unittest.TestCase):
    def setUp(self):
        workspace = tempfile.TemporaryDirectory()
        self.addCleanup(workspace.cleanup)
        self.run_dir = Path(workspace.name)
        self.random = np.random.default_rng(512)
        self.frame = self.random.integers(20, 230, size=(180, 320), dtype=np.uint8)
        self.flat = np.full_like(self.frame, 127)

    def write_scene(self, frames):
        with (self.run_dir / "scene.csv").open("w", encoding="utf-8", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(["seq", "rx_ns", "frame_id"])
            for seq in range(len(frames)):
                writer.writerow([seq, 2_000_000_000 + 100_000_000 * seq, 2 * seq])
        with (self.run_dir / "scene.y8").open("wb") as output:
            for frame in frames:
                output.write(frame.tobytes())

    def run_script(self):
        return subprocess.run(
            [sys.executable, "-B", str(SCRIPT), str(self.run_dir)],
            capture_output=True,
            text=True,
        )

    def read_result(self):
        result = self.run_script()
        self.assertEqual(result.returncode, 0, result.stderr)
        with (self.run_dir / "motion.csv").open(encoding="utf-8", newline="") as source:
            reader = csv.DictReader(source)
            self.assertEqual(reader.fieldnames, ["seq", "rx_ns", "dx", "dy", "quality", "valid"])
            rows = list(reader)
        with (self.run_dir / "scene-summary.json").open(encoding="utf-8") as source:
            return rows, json.load(source)

    def test_signed_motion_and_first_last_delta(self):
        unrelated = self.random.integers(20, 230, size=self.frame.shape, dtype=np.uint8)
        self.write_scene(
            [self.flat] * 2
            + [self.frame] * 9
            + [translate(self.frame, 13, -8), unrelated, self.flat, translate(self.frame, -5, 4)]
        )
        rows, summary = self.read_result()
        self.assertEqual(len(rows), 15)
        self.assertTrue(all(row["valid"] == "0" for row in rows[:10]))
        self.assertEqual(rows[10]["rx_ns"], "3000000000")
        for index, expected_x, expected_y in [(10, 0, 0), (11, 13, -8), (14, -5, 4)]:
            self.assertEqual(rows[index]["valid"], "1")
            self.assertGreater(float(rows[index]["quality"]), 0.9)
            self.assertAlmostEqual(float(rows[index]["dx"]), expected_x, delta=0.25)
            self.assertAlmostEqual(float(rows[index]["dy"]), expected_y, delta=0.25)
        for index in [12, 13]:
            self.assertEqual(rows[index]["valid"], "0")
            self.assertEqual(rows[index]["dx"], "")
            self.assertEqual(rows[index]["dy"], "")
        self.assertEqual(summary["warmup_frames"], 10)
        self.assertEqual(summary["reference_seq"], 2)
        self.assertEqual(summary["usable_frames"], 3)
        self.assertAlmostEqual(summary["relative_motion_px"]["dx"]["span"], 18, delta=0.25)
        self.assertAlmostEqual(summary["relative_motion_px"]["dy"]["span"], 12, delta=0.25)
        self.assertAlmostEqual(summary["first_last_delta_px"]["distance"], np.hypot(5, 4), delta=0.25)
        self.assertGreater(summary["quality"]["median"], 0.9)

    def test_flat_run_has_no_reference_or_motion(self):
        self.write_scene([self.flat] * 12)
        rows, summary = self.read_result()
        self.assertTrue(all(row["valid"] == "0" and row["dx"] == "" for row in rows))
        self.assertEqual(summary["usable_frames"], 0)
        self.assertIsNone(summary["reference_seq"])
        self.assertIsNone(summary["relative_motion_px"])
        self.assertIsNone(summary["first_last_delta_px"])
        self.assertIsNone(summary["quality"])

    def test_truncated_input_is_rejected(self):
        self.write_scene([self.frame] * 2)
        raw_path = self.run_dir / "scene.y8"
        with raw_path.open("r+b") as raw:
            raw.truncate(raw_path.stat().st_size - 1)
        result = self.run_script()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("byte count", result.stderr)
        self.assertFalse((self.run_dir / "motion.csv").exists())


if __name__ == "__main__":
    unittest.main()
