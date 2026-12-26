"""Standard-library tests for the D-PY offline evaluation tools."""

from __future__ import annotations

import csv
import math
import tempfile
import unittest
from pathlib import Path

from scripts.offline.eval_composition import InputError as CompositionInputError
from scripts.offline.eval_composition import evaluate as evaluate_composition
from scripts.offline.eval_composition import percentile as composition_percentile
from scripts.offline.eval_stabilization import InputError as StabilizationInputError
from scripts.offline.eval_stabilization import evaluate as evaluate_stabilization
from scripts.offline.eval_stabilization import percentile as stabilization_percentile


class OfflineToolTests(unittest.TestCase):
    def write_csv(self, folder: str, name: str, fields: list[str], rows: list[dict[str, object]]) -> Path:
        path = Path(folder) / name
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        return path

    def test_stabilization_known_rms_ratio(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            rows = []
            for i in range(1000):
                t = i / 100.0
                base = math.sin(2 * math.pi * 5 * t)
                rows.append({"t_s": t, "base_deg": base, "cam_deg": 0.30 * base + 2.0})
            path = self.write_csv(folder, "stabilization.csv", ["t_s", "base_deg", "cam_deg"], rows)
            result = evaluate_stabilization(path, cutoff_hz=0.5, min_input_rms=0.1)
            self.assertAlmostEqual(result["residual_rms_ratio"], 0.30, places=10)
            self.assertAlmostEqual(result["static_bias_cam_deg"], 2.0, places=10)

    def test_ceil_rank_percentile_boundaries(self) -> None:
        self.assertEqual(stabilization_percentile([9, 1, 5, 3], 0.50), 3)
        self.assertEqual(composition_percentile([9, 1, 5, 3], 0.75), 5)
        self.assertEqual(composition_percentile([9, 1, 5, 3], 0.76), 9)

    def test_composition_excludes_planned_occlusion_and_wrong_person_fails(self) -> None:
        fields = ["t_s", "expected_x", "expected_y", "observed_x", "observed_y",
                  "frame_width", "frame_height", "latency_ms", "detected", "correct_id", "occluded"]
        with tempfile.TemporaryDirectory() as folder:
            rows = [
                dict(zip(fields, [0.0, 500, 400, 500, 400, 1000, 800, 10, 1, 1, 0])),
                dict(zip(fields, [0.2, 500, 400, 500, 400, 1000, 800, 20, 1, 1, 1])),
                dict(zip(fields, [0.4, 500, 400, 500, 400, 1000, 800, 30, 1, 0, 0])),
            ]
            path = self.write_csv(folder, "composition.csv", fields, rows)
            result = evaluate_composition(path)
            self.assertEqual(result["visible_samples"], 2)
            self.assertEqual(result["planned_occluded_excluded"], 1)
            self.assertEqual(result["composition_passes"], 1)
            self.assertEqual(result["composition_rate"], 0.5)
            self.assertEqual(result["latency_ms"], {"p50": 10.0, "p95": 30.0, "p99": 30.0})

    def test_bad_inputs_fail_closed(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            empty = Path(folder) / "empty.csv"
            empty.write_text("t_s,base_deg,cam_deg\n", encoding="utf-8")
            with self.assertRaises(StabilizationInputError):
                evaluate_stabilization(empty)
            flat = self.write_csv(folder, "flat.csv", ["t_s", "base_deg", "cam_deg"],
                                  [{"t_s": i, "base_deg": 1, "cam_deg": 0} for i in range(3)])
            with self.assertRaises(StabilizationInputError):
                evaluate_stabilization(flat, min_input_rms=0.001)
            malformed = self.write_csv(folder, "bad-composition.csv",
                                       ["t_s", "expected_x"], [{"t_s": 0, "expected_x": 1}])
            with self.assertRaises(CompositionInputError):
                evaluate_composition(malformed)
            self.assertEqual(stabilization_percentile([1], 1.0), 1)


if __name__ == "__main__":
    unittest.main()
