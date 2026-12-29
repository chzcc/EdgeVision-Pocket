import csv
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from scripts.field import batch_p3_eval


FIELD_SCRIPTS = Path(__file__).resolve().parents[1] / "scripts" / "field"
FOCUS_HEADER = (
    "frame_id", "pts_ns", "distance_m", "label",
    "laplacian_var", "tenengrad", "low_texture", "cpu_us",
)
CLIP_HEADER = ("clip_id", "category", "split", "path", "fps", "select_frame")
CATEGORIES = ("single", "standup", "turn", "crossing", "occlusion", "exit")
MODES = ("normal", "skip2", "stall300")


def write_csv(path, header, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as target:
        writer = csv.writer(target)
        writer.writerow(header)
        writer.writerows(rows)


def focus_row(distance="1", label="sharp", variance="100", frame=1):
    return (frame, frame * 1_000_000, distance, label, variance, "20", int(label == "low_texture"), "2.5")


def clip_row(clip_id, category="single", split="eval", path=None):
    return (clip_id, category, split, path or f"{clip_id}.mp4", "29.97", "7")


class FieldToolsTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.output = self.root / "out"

    def run_tool(self, name, *args):
        return subprocess.run(
            [sys.executable, "-B", str(FIELD_SCRIPTS / name), *map(str, args), "--out", str(self.output)],
            capture_output=True, text=True, check=False,
        )

    def read_json(self, name):
        return json.loads((self.output / name).read_text(encoding="utf-8"))

    def run_focus(self):
        return self.run_tool("eval_p7a_focus.py", "--input-dir", self.root / "captures")

    def run_p3(self, *args):
        return self.run_tool(
            "batch_p3_eval.py", "--clips-dir", self.root, "--video-eval", self.root / "missing_video_eval", *args,
        )

    def test_stitch_panorama_dry_run_and_fail_closed(self):
        manifest = self.root / "manifest.json"
        report = self.root / "report.json"
        output = self.root / "strip.png"
        shot = "shot_001.jpg"
        (self.root / shot).write_bytes(b"dry-run does not decode images")

        def run(shots, *flags):
            manifest.write_text(json.dumps(dict(mode="panorama", shots=shots)), encoding="utf-8")
            return subprocess.run(
                [sys.executable, "-B", "-S", str(FIELD_SCRIPTS / "stitch_panorama.py"),
                 "--manifest", str(manifest), "--out", str(output), "--report", str(report), *flags],
                capture_output=True, text=True, check=False,
            )

        result = run([shot], "--dry-run")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(report.read_text(encoding="utf-8")),
                         dict(shot_count=1, output_size=None, missing_shots=[], status="dry_run"))
        for shots, error in ((["../evil.jpg"], "invalid relative shot filename"),
                             ([], "non-empty shots list"), (["missing.jpg"], "missing or non-regular shots")):
            with self.subTest(shots=shots):
                result = run(shots, "--dry-run")
                self.assertEqual(result.returncode, 1)
                self.assertIn(error, result.stderr)
                self.assertEqual(json.loads(result.stdout)["status"], "error")
        self.assertEqual(json.loads(result.stdout)["missing_shots"], ["missing.jpg"])
        result = run([shot])
        self.assertEqual(result.returncode, 1)
        self.assertIn("install Pillow or OpenCV", result.stderr)
        self.assertFalse(output.exists())

    def test_focus_perfect_separation_across_four_distances(self):
        for distance in ("0.5", "1", "2", "3"):
            for label, variance in (("sharp", "100"), ("blur", "10")):
                write_csv(
                    self.root / "captures" / distance / label / "samples.csv", FOCUS_HEADER,
                    [focus_row(distance, label, variance, frame) for frame in range(10)],
                )
        write_csv(
            self.root / "captures" / "texture" / "samples.csv", FOCUS_HEADER,
            [focus_row("3", "low_texture", "500", frame) for frame in range(5)],
        )
        result = self.run_focus()
        self.assertEqual(result.returncode, 0, result.stderr)
        summary = self.read_json("summary.json")
        self.assertEqual(summary["balanced_accuracy"], 1.0)
        self.assertEqual(summary["false_reject_rate"], 0.0)
        self.assertEqual((summary["tp"], summary["fn"], summary["fp"], summary["tn"]), (40, 0, 0, 40))
        self.assertEqual(summary["low_texture_count"], 5)
        self.assertEqual(summary["total_samples"], 85)
        self.assertEqual(summary["avg_cpu_us"], 2.5)
        self.assertTrue(summary["sample_requirement_met"])
        self.assertEqual(summary["distances_covered"], [0.5, 1, 2, 3])
        self.assertEqual(summary["distance_shortfall"], [])
        self.assertEqual(summary["per_distance_stats"]["3"], {
            "sharp_count": 10, "blur_count": 10, "low_texture_count": 5,
            "balanced_accuracy": 1.0, "sharp_median_var": 100, "blur_median_var": 10,
        })
        with (self.output / "focus.csv").open(encoding="utf-8", newline="") as source:
            rows = list(csv.DictReader(source))
        self.assertEqual(len(rows), 85)
        for row in rows:
            expected = ("", "") if row["label"] == "low_texture" else (row["label"], "1")
            self.assertEqual((row["predicted"], row["correct"]), expected)

    def test_focus_sample_and_distance_shortfalls(self):
        write_csv(self.root / "captures" / "samples.csv", FOCUS_HEADER, [
            focus_row("0.5"), focus_row("2", "blur", "10"),
        ])
        result = self.run_focus()
        self.assertEqual(result.returncode, 0, result.stderr)
        summary = self.read_json("summary.json")
        self.assertFalse(summary["sample_requirement_met"])
        self.assertEqual(summary["distances_covered"], [0.5, 2])
        self.assertEqual(summary["distance_shortfall"], [1, 3])
        self.assertIsNone(summary["per_distance_stats"]["2"]["balanced_accuracy"])
        self.assertIsNone(summary["per_distance_stats"]["1"]["sharp_median_var"])

    def test_focus_threshold_tie_maximizes_true_negatives(self):
        write_csv(self.root / "captures" / "samples.csv", FOCUS_HEADER, [
            focus_row(variance="1"), focus_row(label="blur", variance="1"),
        ])
        result = self.run_focus()
        self.assertEqual(result.returncode, 0, result.stderr)
        summary = self.read_json("summary.json")
        self.assertEqual(summary["balanced_accuracy"], 0.5)
        self.assertEqual((summary["tn"], summary["fn"], summary["false_reject_rate"]), (1, 1, 1.0))

    def test_focus_invalid_input_fails_closed(self):
        path = self.root / "captures" / "samples.csv"
        cases = (
            ("missing CSV", None, [], "no samples.csv"),
            ("wrong header", ("wrong",), [], "unexpected CSV header"),
            ("NaN", FOCUS_HEADER, [focus_row(variance="NaN")], "non-finite"),
            ("missing blur", FOCUS_HEADER, [focus_row()], "both sharp and blur"),
            ("wrong distance", FOCUS_HEADER, [focus_row(distance="1.5")], "invalid distance_m"),
            ("extra column", FOCUS_HEADER, [(*focus_row(), "extra")], "wrong number of columns"),
        )
        for case, header, rows, message in cases:
            with self.subTest(case=case):
                if header is not None:
                    write_csv(path, header, rows)
                result = self.run_focus()
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(message, result.stderr)
                self.assertFalse(self.output.exists())

    def test_p3_dry_run_generates_eighteen_unique_commands(self):
        rows = [
            clip_row(f"{category}-{split}", category, split)
            for category in CATEGORIES
            for split in ("train", "eval")
        ]
        write_csv(self.root / "clips.csv", CLIP_HEADER, rows)
        result = self.run_p3("--dry-run")
        self.assertEqual(result.returncode, 0, result.stderr)
        plan = self.read_json("p3_plan.json")
        self.assertEqual(plan["categories_present"], list(CATEGORIES))
        self.assertEqual(plan["missing_categories"], [])
        self.assertEqual(plan["eval_categories_missing"], [])
        commands = plan["commands"]
        self.assertEqual(len(commands), 18)
        self.assertEqual(
            {(command["clip_id"], command["mode"]) for command in commands},
            {(f"{category}-eval", mode) for category in CATEGORIES for mode in MODES},
        )
        self.assertEqual(len({tuple(command["video_eval"]) for command in commands}), 18)
        for command in commands:
            self.assertEqual(command["ffmpeg"], [
                "ffmpeg", "-nostdin", "-i", str(self.root.resolve() / f"{command['clip_id']}.mp4"),
                "-vf", "scale=640:360", "-pix_fmt", "nv12", "-f", "rawvideo", "-",
            ])
            self.assertEqual(command["video_eval"][1:4], ["--nv12-stream", "-", "--out"])
            self.assertEqual(command["video_eval"][5:], ["--fps", "29.97", "--select-frame", "7"])
            self.assertEqual(Path(command["events_json"]).parent, Path(command["video_eval"][4]))
        self.assertEqual(list(self.output.iterdir()), [self.output / "p3_plan.json"])

    def test_p3_dry_run_reports_missing_eval_coverage(self):
        write_csv(self.root / "clips.csv", CLIP_HEADER, [clip_row("single-train", split="train")])
        result = self.run_p3("--dry-run")
        self.assertEqual(result.returncode, 0, result.stderr)
        plan = self.read_json("p3_plan.json")
        self.assertEqual(plan["missing_categories"], list(CATEGORIES[1:]))
        self.assertEqual(plan["eval_categories_missing"], list(CATEGORIES))
        self.assertEqual(plan["commands"], [])
        result = self.run_p3()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("missing eval categories", result.stderr)
        self.assertFalse((self.output / "p3_summary.json").exists())

    def test_p3_invalid_manifest_fails_closed(self):
        cases = (
            ("overlapping paths", CLIP_HEADER, [
                clip_row("eval", path="same.mp4"), clip_row("train", split="train", path="folder/../same.mp4"),
            ], "shared by train and eval"),
            ("duplicate IDs", CLIP_HEADER, [clip_row("one"), clip_row("one", path="other.mp4")], "duplicate clip_id"),
            ("missing column", CLIP_HEADER[:-1], [clip_row("one")[:-1]], "invalid CSV columns"),
            ("unknown category", CLIP_HEADER, [clip_row("one", category="unknown")], "invalid category"),
            ("unknown split", CLIP_HEADER, [clip_row("one", split="test")], "invalid category or split"),
        )
        for case, header, rows, message in cases:
            with self.subTest(case=case):
                write_csv(self.root / "clips.csv", header, rows)
                result = self.run_p3("--dry-run")
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(message, result.stderr)
                self.assertFalse(self.output.exists())

    def test_p3_pipeline_aggregates_matching_replay_without_triple_counting_events(self):
        report = {
            "total_frames": 10, "video": {"trailing_bytes": 0},
            "safety_replays": [
                {
                    "mode": mode, "false_authorizations": int(mode == "skip2"),
                    "expired_overrides": int(mode == "stall300"), "revivals_after_revoke": 0,
                }
                for mode in MODES
            ],
            "occlusion_recoveries": [{"track_id": 1}],
            "crossing_events": [{"track_a": 1, "track_b": 2}],
        }
        producer = [sys.executable, "-B", "-c", "import sys; sys.stdout.write(sys.argv[1])", json.dumps(report)]
        consumer = (
            "import pathlib, sys; "
            "pathlib.Path(sys.argv[1]).write_bytes(sys.stdin.buffer.read()); "
            "sys.exit(int(sys.argv[2]))"
        )
        commands = []
        self.output.mkdir()
        for mode in MODES:
            events = self.output / f"{mode}.json"
            commands.append({
                "clip_id": "one", "category": "crossing", "mode": mode, "select_frame": 7,
                "ffmpeg": producer,
                "video_eval": [sys.executable, "-B", "-c", consumer, str(events), "1"],
                "events_json": str(events),
            })
        self.assertFalse(batch_p3_eval.run_batch(commands, {}, self.output))
        summary = self.read_json("p3_summary.json")
        self.assertFalse(summary["passed"])
        self.assertEqual(summary["run_count"], 3)
        self.assertEqual(summary["false_authorizations"], 1)
        self.assertEqual(summary["expired_overrides"], 1)
        self.assertEqual(summary["revivals_after_revoke"], 0)
        self.assertEqual(summary["occlusion_recoveries"], 1)
        self.assertEqual(summary["crossings"], 1)
        with (self.output / "tracks_summary.csv").open(encoding="utf-8", newline="") as source:
            rows = list(csv.DictReader(source))
        self.assertEqual([(row["mode"], row["false_authorizations"]) for row in rows],
                         [("normal", "0"), ("skip2", "1"), ("stall300", "0")])


if __name__ == "__main__":
    unittest.main()
