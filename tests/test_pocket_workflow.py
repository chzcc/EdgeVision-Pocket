"""Offline regression tests. No hardware or project evidence is modified."""

import json
from pathlib import Path
import sys
import tempfile
import unittest
from datetime import datetime, timezone
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import pocket_workflow as workflow


class WorkflowTest(unittest.TestCase):
    def test_same_instant_preserves_both_runs(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(workflow, "datetime") as clock:
            clock.now.return_value = datetime(2026, 12, 23, tzinfo=timezone.utc)
            first = workflow.create_run("P1-B", "pty", Path(tmp))
            (first / "NOTES.md").write_text("retain me", encoding="utf-8")
            second = workflow.create_run("P1-B", "pty", Path(tmp))
            self.assertNotEqual(first, second)
            self.assertEqual((first / "NOTES.md").read_text(encoding="utf-8"), "retain me")
            for directory in (first, second):
                data = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
                self.assertEqual(data["run_id"], directory.name)
                self.assertEqual(data["status"], "NOT_RUN")

    def test_scan_returns_only_candidate_positions(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "sample.log"
            source.write_text(
                "start\nCRC mismatch\ntimeout A\nAddressSanitizer: error\ntimeout B\n越限\n",
                encoding="utf-8",
            )
            hits = workflow.scan(source)
            self.assertEqual(set(hits), {"uart", "timeout", "sanitizer", "control"})
            self.assertEqual(hits["timeout"], {"first": 3, "lines": 2, "last": 5})
            self.assertEqual(hits["uart"]["first"], 2)
            source.write_text("normal operation\n", encoding="utf-8")
            self.assertEqual(workflow.scan(source), {})


if __name__ == "__main__":
    unittest.main()
