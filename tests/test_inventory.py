"""Synthetic P0 capture regressions. No devices or stored logs required."""
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "inventory"))
import audit_capture
import hold_probe


class ProbeTest(unittest.TestCase):
    def test_legacy_start_cannot_overwrite_yaw_trigger(self):
        for args in ([], ["--previous-controls", "90,90,08"]):
            with patch.object(sys, "argv", ["hold_probe", "--stationary-uart1", *args]), \
                    patch.object(hold_probe.subprocess, "run") as probe, \
                    contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as failure:
                    hold_probe.main()
                self.assertEqual(failure.exception.code, 2)
                probe.assert_not_called()


class CaptureTest(unittest.TestCase):
    def run_series(self, number, count=1000, restarts=10):
        def row(i):
            return (f"P0,{i},{number(i)},{i},{10000000*i},3840,2160,3840,2160,"
                    "8,2,8294400,4147200,16,235,1\n")

        log = "".join(f"RESTART {i+1}\n{row(0)}P0_COMPLETE\nrestart_exit=0\n"
                      for i in range(restarts))
        log += "BEGIN_SERIES\n" + "".join(row(i) for i in range(count))
        log += "P0_COMPLETE\nEND_SERIES\nexit=0\n"
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "capture-raw.log").write_text(log, encoding="utf-8")
            with contextlib.redirect_stdout(io.StringIO()):
                audit_capture.audit(root)
            return json.loads((root / "capture-summary.json").read_text())

    def test_full_count_can_hide_skipped_ids(self):
        result = self.run_series(lambda i: i + (i >= 2) + (i >= 501))
        self.assertEqual(result["missing_ranges_inclusive"], [[2, 2], [502, 502]])
        self.assertEqual(result["missing"], 2)
        self.assertEqual(result["rx_p95_ms"], 10)

    def test_duplicate_is_fatal(self):
        with self.assertRaisesRegex(ValueError, "anomalies"):
            self.run_series(lambda i: i - (i == 220))

    def test_truncated_trial(self):
        with self.assertRaisesRegex(ValueError, "wrong count"):
            self.run_series(int, count=999)
        with self.assertRaisesRegex(ValueError, "incomplete session"):
            self.run_series(int, restarts=9)


if __name__ == "__main__":
    unittest.main()
