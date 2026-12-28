import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "p1c" / "join_axis.py"


class AxisAlignmentTest(unittest.TestCase):
    def setUp(self):
        workspace = tempfile.TemporaryDirectory()
        self.addCleanup(workspace.cleanup)
        self.run_dir = Path(workspace.name)
        self.serial = []
        self.motion = []

    def phase(self, cycle, name, command, shift, count=5, valid=True, yaw=0, *, mtr_yaw=None):
        for _ in range(count):
            seq = len(self.serial)
            rx_ns = 2_000_000_000 + seq * 100_000_000
            self.serial.append([
                seq, rx_ns - 1_000_000, rx_ns, name, cycle, command, 0, 20 * shift, yaw,
                20 * shift, 0, 0,
            ])
            self.motion.append([seq, rx_ns, 0, shift if valid else "", 1 if valid else 0, int(valid)])
            if mtr_yaw is not None:
                self.serial[-1][5] = self.serial[-1][7] = self.serial[-1][9] = 0
                self.serial[-1][11] = mtr_yaw
                self.serial[-1].append(command)
                self.motion[-1][2:4] = [shift, 0]

    def run_alignment(self, *, yaw=False):
        serial_fields = ("seq,tx_ns,rx_ns,phase,cycle,pitch_cmd,cam_roll,cam_pitch,cam_yaw,"
                         "mtr_pitch,mtr_roll,mtr_yaw")
        if yaw:
            serial_fields += ",yaw_cmd"
        inputs = (
            ("serial.csv", serial_fields, self.serial),
            ("motion.csv", "seq,rx_ns,dx,dy,quality,valid", self.motion),
        )
        for name, fields, rows in inputs:
            with (self.run_dir / name).open("w", encoding="utf-8", newline="") as output:
                writer = csv.writer(output)
                writer.writerow(fields.split(","))
                writer.writerows(rows)
        result = subprocess.run(
            [sys.executable, "-B", str(SCRIPT), str(self.run_dir)], capture_output=True, text=True
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        with (self.run_dir / "axis-map.csv").open(encoding="utf-8", newline="") as source:
            rows = list(csv.DictReader(source))
        summary = json.loads((self.run_dir / "alignment.json").read_text(encoding="utf-8"))
        self.assertEqual(summary["external_video"], "UNVERIFIED")
        return rows, summary

    def test_five_cycles_and_missing_image_coverage(self):
        self.phase(0, "baseline", 0, 0, count=20)
        for cycle in range(1, 6):
            self.phase(cycle, "positive", 5, 2)
            self.phase(cycle, "hold_pos", 0, 4)
            self.phase(cycle, "negative", -5, 2)
            self.phase(cycle, "hold_neg", 0, 0)
        rows, summary = self.run_alignment()
        self.assertEqual(summary["half_cycles"], {"OBSERVED": 10, "UNKNOWN": 0, "INCONSISTENT": 0})
        self.assertEqual([float(row["dy_px"]) for row in rows], [4, -4] * 5)
        self.assertEqual([float(row["cam_pitch_deg"]) for row in rows], [0.8, -0.8] * 5)
        for serial_row, motion_row in zip(self.serial, self.motion):
            if serial_row[3:5] == ["hold_pos", 3]:
                motion_row[2:] = ["", "", 0, 0]
        rows, summary = self.run_alignment()
        self.assertEqual(summary["half_cycles"], {"OBSERVED": 8, "UNKNOWN": 2, "INCONSISTENT": 0})
        self.assertTrue(all(row["status"] == "UNKNOWN" for row in rows[4:6]))

    def test_static_shared_windows_unwrap_camera_yaw(self):
        self.phase(0, "baseline", 0, 0, count=31, yaw=17990)
        self.phase(0, "baseline", 0, 1, count=21, yaw=-17990)
        rows, summary = self.run_alignment()
        self.assertEqual(rows, [])
        self.assertEqual(summary["mode"], "static")
        self.assertEqual(summary["status"], "OBSERVED")
        self.assertAlmostEqual(summary["delta"]["cam_yaw_deg"], 0.2)
        self.assertEqual(summary["delta"]["mtr_yaw_deg"], 0)
        self.assertEqual(summary["delta"]["dy_px"], 1)
        self.assertEqual(summary["first"]["start_ns"], 3_000_000_000)

    def test_yaw_alignment_uses_encoder_with_camera_yaw_drift(self):
        self.phase(0, "baseline", 0, 0, count=20, yaw=-5000, mtr_yaw=0)
        for cycle in range(1, 6):
            self.phase(cycle, "positive", 30, 2, mtr_yaw=60)
            self.phase(cycle, "hold_pos", 0, 4, yaw=0, mtr_yaw=120)
            self.phase(cycle, "negative", -30, 2, mtr_yaw=60)
            self.phase(cycle, "hold_neg", 0, 0, yaw=5000, mtr_yaw=0)
        rows, summary = self.run_alignment(yaw=True)
        self.assertEqual(summary["mode"], "yaw")
        self.assertEqual(summary["half_cycles"], {"OBSERVED": 10, "UNKNOWN": 0, "INCONSISTENT": 0})
        self.assertEqual([int(row["yaw_cmd"]) for row in rows], [30, -30] * 5)
        self.assertEqual({row["pitch_cmd"] for row in rows}, {"0"})
        self.assertEqual([float(row["mtr_yaw_deg"]) for row in rows], [1.2, -1.2] * 5)
        self.assertEqual([float(row["cam_yaw_deg"]) for row in rows[:2]], [50, 50])
        self.assertEqual([float(row["dx_px"]) for row in rows], [4, -4] * 5)
        self.assertEqual({row["image_axis"] for row in rows}, {"dx_px"})

        for row in self.serial:
            if row[3:5] == ["hold_neg", 5]:
                row[11] = 240
        _, summary = self.run_alignment(yaw=True)
        self.assertEqual(summary["half_cycles"], {"OBSERVED": 8, "UNKNOWN": 0, "INCONSISTENT": 2})


if __name__ == "__main__":
    unittest.main()
