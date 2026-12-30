import csv
from contextlib import redirect_stderr
import io
import json
import stat
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from queue import Queue
from types import SimpleNamespace
from unittest.mock import Mock, patch

from scripts.field import batch_p3_eval, bench_eco_and_pose, iq_eval, stitch_panorama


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

    def test_iq_sharma_reference_pairs(self):
        pairs = (
            ((50, 2.6772, -79.7751), (50, 0, -82.7485), 2.0425),
            ((50, 3.1571, -77.2803), (50, 0, -82.7485), 2.8615),
            ((50, -1.1848, -84.8006), (50, 0, -82.7485), 1.0000),
            ((50, 2.4900, -0.0010), (50, -2.4900, 0.0010), 7.1792),
            ((50, 2.4900, -0.0010), (50, -2.4900, 0.0011), 7.2195),
        )
        for reference, sample, expected in pairs:
            with self.subTest(reference=reference, sample=sample):
                self.assertAlmostEqual(iq_eval.delta_e_2000(reference, sample), expected, delta=1e-4)
                self.assertAlmostEqual(iq_eval.delta_e_2000(sample, reference), expected, delta=1e-4)

    def test_iq_reports_ramp_and_preview_record_consistency(self):
        source = self.root / "chart.json"
        reference = self.root / "reference.json"
        references = [[100, 100, 100], [180, 90, 60]]
        reference.write_text(json.dumps({"references": references}), encoding="utf-8")
        data = dict(samples=[[103, 100, 98], references[1]], grayscale=[0, 0.0625, 0.25, 0.5625, 1],
                    preview=references, recording=references)
        source.write_text(json.dumps(data), encoding="utf-8")
        result = self.run_tool("iq_eval.py", "--input", source, "--reference", reference)
        self.assertEqual(result.returncode, 0, result.stderr)
        report = self.read_json("IQ_REPORT.json")
        self.assertTrue(report["passed"] and report["grayscale_monotonic"])
        self.assertAlmostEqual(report["grayscale_gamma"], 2)
        self.assertAlmostEqual(report["grayscale_rms_error"], 0)
        self.assertEqual(report["consistency_mean_de"], 0)
        self.assertGreater(report["max_delta_e"], report["mean_delta_e"])
        self.assertGreater(report["mean_delta_c"], 0)
        self.assertIn("**PASS**", (self.output / "IQ_REPORT.md").read_text(encoding="utf-8"))
        data["recording"] = [[0, 0, 0], [0, 0, 0]]
        data["grayscale"] = [0, 0.75, 0.5, 1]
        source.write_text(json.dumps(data), encoding="utf-8")
        result = self.run_tool("iq_eval.py", "--input", source, "--reference", reference)
        self.assertEqual(result.returncode, 1)
        report = self.read_json("IQ_REPORT.json")
        self.assertFalse(report["passed"] or report["grayscale_monotonic"])
        self.assertGreater(report["consistency_mean_de"], 3)

    def test_iq_rejects_malformed_json_and_invalid_types(self):
        source = self.root / "chart.json"
        valid = '{"references":[[128,128,128]],"samples":[[128,128,128]],"grayscale":[0,0.5,1]}'
        malformed = ("{", valid.replace("0.5", "NaN"), valid.replace("0.5", "1e999"),
                     valid.replace("0.5", "true"), valid.replace("[128,128,128]", "[true,128,128]"),
                     valid.replace("[128,128,128]", "[256,128,128]"),
                     valid[:-1] + ',"grayscale":[0,0.5,1]}',
                     valid[:-1] + ',"preview":[[128,128,128]]}')
        for value in malformed:
            with self.subTest(value=value):
                source.write_text(value, encoding="utf-8")
                self.assertEqual(self.run_tool("iq_eval.py", "--input", source).returncode, 1)
                self.assertFalse(self.output.exists())

    def test_iq_rejects_symlinked_parents_and_leaves(self):
        data = '{"references":[[128,128,128]],"samples":[[128,128,128]],"grayscale":[0,0.5,1]}'
        real = self.root / "real"
        real.mkdir()
        source = real / "chart.json"
        source.write_text(data, encoding="utf-8")
        parent_link = self.root / "linked"
        leaf_link = self.root / "linked.json"
        out_leaf = self.output / "IQ_REPORT.json"
        self.output.mkdir()
        lstat = iq_eval.os.lstat

        # Match the field acceptance tests and exercise lstat even without Windows symlink privileges.
        for link, input_path, output_path in (
                (parent_link, parent_link / source.name, self.output),
                (leaf_link, leaf_link, self.output),
                (out_leaf, source, self.output),
                (parent_link, source, parent_link / "out")):
            with self.subTest(link=link, input_path=input_path, output_path=output_path):
                def lstat_with_link(path, *args, **kwargs):
                    if Path(path) == link:
                        return SimpleNamespace(st_mode=stat.S_IFLNK)
                    return lstat(path, *args, **kwargs)

                stderr = io.StringIO()
                with patch.object(iq_eval.os, "lstat", side_effect=lstat_with_link), redirect_stderr(stderr):
                    status = iq_eval.main(["--input", str(input_path), "--out", str(output_path)])
                self.assertEqual(status, 1)
                self.assertIn("symlinked path rejected", stderr.getvalue())
        self.assertEqual(source.read_text(encoding="utf-8"), data)
        self.assertEqual(list(self.output.iterdir()), [])
        self.assertFalse((parent_link / "out").exists())

    def run_focus(self):
        return self.run_tool("eval_p7a_focus.py", "--input-dir", self.root / "captures")

    def run_p3(self, *args):
        return self.run_tool(
            "batch_p3_eval.py", "--clips-dir", self.root, "--video-eval", self.root / "missing_video_eval", *args,
        )

    def field_acceptance(self, *args):
        return self.run_tool("run_field_acceptance.py", "--artifacts-dir", self.root / "artifacts", *args)

    def write_field_summary(self, directory, data):
        path = self.root / "artifacts" / directory / "summary.json"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data) if isinstance(data, dict) else data, encoding="utf-8")

    def test_field_acceptance_dry_run_lists_order_and_schema(self):
        result = self.field_acceptance("--dry-run")
        self.assertEqual(result.returncode, 0, result.stderr)
        report = self.read_json("ACCEPTANCE_SCORECARD.json")
        tracks = ["B2/P7-A", "B3/P3", "B4/P4", "B5/P5", "B6/P6"]
        self.assertTrue(report["dry_run"])
        self.assertEqual(report["status"], "PENDING_HARDWARE")
        self.assertEqual([track["id"] for track in report["tracks"]], tracks)
        self.assertEqual([result.stdout.index(track) for track in tracks],
                         sorted(result.stdout.index(track) for track in tracks))
        self.assertIn("balanced_accuracy", result.stdout)
        self.assertIn("p6_handheld/summary.json", result.stdout)
        self.assertEqual((self.output / "ACCEPTANCE_SCORECARD.md").read_text(encoding="utf-8"), result.stdout)

    def test_field_acceptance_all_missing(self):
        result = self.field_acceptance()
        self.assertEqual((result.returncode, result.stdout.strip()), (2, "PENDING_HARDWARE"))
        report = self.read_json("ACCEPTANCE_SCORECARD.json")
        self.assertFalse(report["dry_run"])
        self.assertEqual(report["status"], "PENDING_HARDWARE")
        self.assertEqual(len(report["tracks"]), 5)
        for track in report["tracks"]:
            self.assertEqual((track["status"], track["metrics"]), ("PENDING_HARDWARE", {}))

    def test_field_acceptance_rejects_malformed_invalid_and_below_threshold(self):
        valid = dict(distances_covered=[0.5, 1, 2, 3], sample_requirement_met=True, balanced_accuracy=0.85)
        for invalid, issue in (
            ("{", "invalid summary"), ("[]", "expected a JSON object"),
            ('{"balanced_accuracy": 0.85, "balanced_accuracy": 0.9}', "duplicate JSON key"),
            ('{"balanced_accuracy": NaN}', "non-finite JSON number"),
            ('{"balanced_accuracy": 1e999}', "non-finite JSON number"),
            ({}, "missing field balanced_accuracy"),
            ({**valid, "sample_requirement_met": 1}, "sample_requirement_met must be true"),
            ({**valid, "balanced_accuracy": 0.849}, "balanced_accuracy must be"),
        ):
            with self.subTest(invalid=invalid):
                self.write_field_summary("p7a_focus", invalid)
                result = self.field_acceptance()
                self.assertEqual((result.returncode, result.stdout.strip()), (1, "FAIL"))
                report = self.read_json("ACCEPTANCE_SCORECARD.json")
                self.assertEqual(report["status"], "FAIL")
                self.assertEqual(report["tracks"][0]["status"], "FAIL")
                self.assertIn(issue, "\n".join(report["tracks"][0]["issues"]))
                self.assertEqual(report["tracks"][1]["status"], "PENDING_HARDWARE")

    def test_field_acceptance_partial_pass(self):
        self.write_field_summary("p7a_focus",
                                 dict(distances_covered=[0.5, 1, 2, 3], sample_requirement_met=True,
                                      balanced_accuracy=0.91, total_samples=80))
        result = self.field_acceptance()
        self.assertEqual(result.returncode, 2, result.stderr)
        report = self.read_json("ACCEPTANCE_SCORECARD.json")
        self.assertEqual(report["status"], "PENDING_HARDWARE")
        self.assertEqual([track["status"] for track in report["tracks"]],
                         ["PASS"] + ["PENDING_HARDWARE"] * 4)
        self.assertEqual(report["tracks"][0]["metrics"]["balanced_accuracy"], 0.91)

    def test_field_acceptance_full_pass(self):
        summaries = {
            "p7a_focus": dict(distances_covered=[0.5, 1, 2, 3], sample_requirement_met=True, balanced_accuracy=0.85),
            "p3_eval": dict(detector_mode="pose", annotated_clip_count=18, eval_clip_count=6,
                            eval_categories_missing=[], run_count=18, false_authorizations=0, expired_overrides=0,
                            revivals_after_revoke=0, pose_anchor_metrics_verified=True, passed=True),
            "p4_servo": dict(authorized_step=True, step_trials=20, step_passed_trials=18, min_direction_passes=4,
                             limit_hits=0, unauthorized_outputs=0, bbox_composition_rate=0.60,
                             min_eye_line_trial_rate=0.85, wrong_subject_switches=0, auto_restarts_after_revoke=0),
            "p5_snapshot": dict(angular_rate_feedback_verified=True, trials=20, successful_snapshots=18,
                                wrong_frames=0, duplicates=0, false_successes=0),
            "p6_handheld": dict(yaw_residual_ratio=0.50, pitch_residual_ratio=0.65, roll_residual_ratio=0.70,
                                min_composition_rate=0.8, wrong_subject_switches=0, end_to_end_sample_verified=True),
        }
        for directory, summary in summaries.items():
            self.write_field_summary(directory, summary)
        result = self.field_acceptance()
        self.assertEqual((result.returncode, result.stdout.strip()), (0, "PASS"))
        report = self.read_json("ACCEPTANCE_SCORECARD.json")
        self.assertEqual(report["status"], "PASS")
        self.assertEqual([track["status"] for track in report["tracks"]], ["PASS"] * 5)
        self.assertIn("## B6/P6 - PASS", (self.output / "ACCEPTANCE_SCORECARD.md").read_text(encoding="utf-8"))

    def test_field_acceptance_rejects_symlinks_before_reading(self):
        import stat as stat_mod
        from types import SimpleNamespace
        from scripts.field import run_field_acceptance

        valid_target = self.root / "real_summary.json"
        valid_target.write_text(
            json.dumps(dict(distances_covered=[0.5, 1, 2, 3], sample_requirement_met=True, balanced_accuracy=0.95)),
            encoding="utf-8",
        )
        track = run_field_acceptance.TRACKS[0]
        # Parent directory symlink and leaf file symlink must fail closed before open().
        for label, symlink_at in (("parent", "p7a_focus"), ("leaf", "summary.json")):
            with self.subTest(symlink_at=label):
                def fake_lstat(path, *, _at=symlink_at):
                    mode = stat_mod.S_IFLNK if Path(path).name == _at else stat_mod.S_IFDIR
                    return SimpleNamespace(st_mode=mode)

                with patch.object(run_field_acceptance.os, "lstat", side_effect=fake_lstat):
                    entry = run_field_acceptance.score_track(self.root, track, False)
                self.assertEqual(entry["status"], "FAIL")
                self.assertIn("symlink", "\n".join(entry["issues"]))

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

    def test_stitch_panorama_rejects_symlink_input(self):
        manifest, link = self.root / "manifest.json", self.root / "link.ppm"
        target = self.root / "source.ppm"
        target.write_bytes(b"P6\n1 1\n255\n\xff\x00\x00")
        manifest.write_text(json.dumps(dict(mode="panorama", shots=[link.name])), encoding="utf-8")
        try:
            link.symlink_to(target)
        except OSError:
            # Windows can deny symlink creation to an unprivileged test runner.
            with patch.object(Path, "is_symlink", autospec=True, side_effect=lambda path: path == link):
                with self.assertRaisesRegex(ValueError, "regular file inside"):
                    stitch_panorama.load_manifest(manifest)
        else:
            with self.assertRaisesRegex(ValueError, "regular file inside"):
                stitch_panorama.load_manifest(manifest)

    def test_stitch_panorama_rejects_absolute_path_outside_manifest(self):
        folder = self.root / "shots"
        folder.mkdir()
        manifest = folder / "manifest.json"
        outside = self.root / "outside.ppm"
        outside.write_bytes(b"P6\n1 1\n255\n\xff\x00\x00")
        manifest.write_text(json.dumps(dict(mode="panorama", shots=[outside.as_posix()])), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "invalid relative shot filename"):
            stitch_panorama.load_manifest(manifest)

    def test_stitch_panorama_joins_multiple_ppm_images_horizontally(self):
        class PpmImage:
            """Pixel I/O fixture for the Pillow adapter using binary RGB PPM."""

            def __init__(self, size, pixels=None):
                self.size = size
                self.width, self.height = size
                self.pixels = bytearray(pixels) if pixels is not None else bytearray(size[0] * size[1] * 3)

            @classmethod
            def open(cls, path):
                magic, size, maximum, pixels = path.read_bytes().split(b"\n", 3)
                if (magic, maximum) != (b"P6", b"255"):
                    raise ValueError("invalid test PPM")
                return cls(tuple(map(int, size.split())), pixels)

            @classmethod
            def new(cls, mode, size):
                return cls(size).convert(mode)

            def convert(self, mode):
                if mode != "RGB":
                    raise ValueError("expected RGB image")
                return self

            def __enter__(self):
                return self

            def __exit__(self, *_):
                pass

            def paste(self, image, position):
                x, y = position
                width, height = image.size
                for row in range(height):
                    start = 3 * ((row + y) * self.size[0] + x)
                    self.pixels[start:start + 3 * width] = image.pixels[row * 3 * width:(row + 1) * 3 * width]

            def save(self, path):
                path.write_bytes(f"P6\n{self.size[0]} {self.size[1]}\n255\n".encode() + self.pixels)

        red, blue = b"\xff\x00\x00", b"\x00\x00\xff"
        left, right, out = (self.root / name for name in ("left.ppm", "right.ppm", "strip.ppm"))
        left.write_bytes(b"P6\n2 2\n255\n" + red * 4)
        right.write_bytes(b"P6\n1 2\n255\n" + blue * 2)
        self.assertEqual(stitch_panorama.pillow_strip(PpmImage, [left, right], out, 0), (3, 2))
        self.assertEqual(out.read_bytes(), b"P6\n3 2\n255\n" + (red * 2 + blue) * 2)

    def test_eco_and_pose_summary_uses_counter_deltas_and_percentiles(self):
        samples = [
            dict(mono_ns=1_000_000_000, power_mode="eco_10hz", infer_frames=40, jpeg_frames=20,
                 preview_drops=2, frame_age_ms=5, infer_ms=8, cpu_percent=None, rss_kib=4096, temp_c=52),
            dict(mono_ns=2_000_000_000, power_mode="eco_10hz", infer_frames=50, jpeg_frames=24,
                 preview_drops=2, frame_age_ms=10, infer_ms=10, cpu_percent=35),
            dict(mono_ns=3_000_000_000, power_mode="active_30hz", infer_frames=60, jpeg_frames=28,
                 preview_drops=3, frame_age_ms=50, cpu_percent=40),
        ]
        summary = bench_eco_and_pose.summarize(samples)
        self.assertEqual(summary["power_mode"], {"eco_10hz": 2, "active_30hz": 1})
        self.assertEqual((summary["samples"], summary["bpu_fps"], summary["jpeg_fps"], summary["preview_drops"]),
                         (3, 10, 4, 1))
        self.assertEqual(summary["frame_age_ms"], dict(p50=10, p95=50, max=50))
        self.assertEqual(summary["cpu_percent"], dict(p50=35, p95=40, max=40))
        self.assertEqual(summary["rss_kib"]["max"], 4096)
        self.assertEqual(summary["temp_c"]["max"], 52)
        self.assertFalse(summary["counter_reset"])
        samples[1].update(infer_frames=1, jpeg_frames=0, preview_drops=0)
        reset = bench_eco_and_pose.summarize(samples)
        self.assertTrue(reset["counter_reset"])
        self.assertEqual((reset["bpu_fps"], reset["jpeg_fps"], reset["preview_drops"]), (None, None, None))
        self.assertIsNone(bench_eco_and_pose.summarize([])["bpu_fps"])
        with patch.object(bench_eco_and_pose.sys, "platform", "win32"):
            self.assertEqual(bench_eco_and_pose.ProcessMetrics(1).sample(1),
                             dict(cpu_percent=None, rss_kib=None, temp_c=None))

    def test_eco_phase_waits_for_verified_power_mode(self):
        def frame(second, mode, infer, jpeg=None, age_ms=0):
            stamp = second * 1_000_000_000
            return stamp, dict(type="telemetry",
                               camera=dict(fresh=age_ms <= 150, frame_pts_ns=stamp - age_ms * 1_000_000,
                                           jpeg_frames=jpeg),
                               bpu=dict(power_mode=mode, infer_frames=infer))

        for second_sample, verified in (
                (frame(4, "eco_10hz", 60, 24, age_ms=151), True),
                (frame(4, "eco_10hz", 50, 24), False),
                (frame(4, "eco_10hz", 60, 20), False),
                (frame(4, "eco_10hz", 50, 20), False),
                (None, False)):
            with self.subTest(second_sample=second_sample):
                messages = Queue()
                messages.put((1_000_000_000, dict(type="ack", id=2, ok=True)))
                messages.put(frame(2, "active_30hz", 20))
                messages.put(frame(3, "eco_10hz" if second_sample else "active_30hz", 50, 20))
                if second_sample:
                    messages.put(second_sample)
                with patch.object(bench_eco_and_pose, "next_message", side_effect=lambda queue, _: (
                        queue.get_nowait() if not queue.empty() else None)), \
                        patch.object(bench_eco_and_pose.time, "monotonic", return_value=1), \
                        patch.object(bench_eco_and_pose, "ProcessMetrics") as metrics:
                    metrics.return_value.sample.return_value = {}
                    summary = bench_eco_and_pose.phase(Mock(), messages, 2, True, 1, 3)
                self.assertEqual(summary["eco_verified"], verified)
                if verified:
                    self.assertEqual((summary["status"], summary["samples"], summary["bpu_fps"]), ("ok", 2, 10))
                    self.assertEqual(summary["power_mode"], {"eco_10hz": 2})
                    self.assertEqual(summary["stale_samples"], 1)
                    self.assertEqual(summary["frame_age_ms"], dict(p50=0.0, p95=151.0, max=151.0))
                elif second_sample:
                    self.assertEqual((summary["status"], summary["samples"]), ("unverified_eco_mode", 2))
                else:
                    self.assertEqual((summary["status"], summary["samples"]), ("unverified_eco_mode", 0))
                    report = dict(bridge_exit_code=0, status=summary["status"], eco_verified=False,
                                  phases={"eco_10hz": summary})
                    self.output.mkdir()
                    bench_eco_and_pose.write_report(self.output, report)
                    self.assertFalse(self.read_json("summary.json")["eco_verified"])
                    self.assertIn("unverified_eco_mode", (self.output / "REPORT.md").read_text(encoding="utf-8"))

        mixed = Queue()
        mixed.put((1_000_000_000, dict(type="ack", id=2, ok=True)))
        mixed.put(frame(2, "eco_10hz", 20, 20))
        mixed.put(frame(3, "active_30hz", 50, 24))
        with patch.object(bench_eco_and_pose, "next_message", side_effect=lambda queue, _: (
                queue.get_nowait() if not queue.empty() else None)), \
                patch.object(bench_eco_and_pose.time, "monotonic", return_value=1), \
                patch.object(bench_eco_and_pose, "ProcessMetrics") as metrics:
            metrics.return_value.sample.return_value = {}
            summary = bench_eco_and_pose.phase(Mock(), mixed, 2, True, 2, 3)
        self.assertFalse(summary["eco_verified"])
        self.assertEqual(summary["status"], "unverified_eco_mode")

    def test_eco_benchmark_reports_exit_code_on_premature_eof(self):
        process = Mock(stdin=io.BytesIO(), stdout=io.BytesIO())
        process.poll.return_value = process.wait.return_value = 17
        args = SimpleNamespace(bridge=self.root / "bridge", out=self.root, detector_mode=None,
                               model=None, no_bpu=False, phase_s=1, eco_wait_s=5)
        with patch.object(bench_eco_and_pose.subprocess, "Popen") as popen:
            popen.return_value.__enter__.return_value = process
            with self.assertRaisesRegex(RuntimeError, r"closed its telemetry stream \(exit code 17\)"):
                bench_eco_and_pose.run(args)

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

    def test_p3_dry_run_generates_one_pose_command_per_eval_clip(self):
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
        self.assertEqual(len(commands), 6)
        self.assertEqual(
            {command["clip_id"] for command in commands}, {f"{category}-eval" for category in CATEGORIES},
        )
        self.assertEqual(len({tuple(command["video_eval"]) for command in commands}), 6)
        for command in commands:
            self.assertEqual(command["modes"], list(MODES))
            self.assertEqual(command["ffmpeg"], [
                "ffmpeg", "-nostdin", "-i", str(self.root.resolve() / f"{command['clip_id']}.mp4"),
                "-vf", "scale=640:360", "-pix_fmt", "nv12", "-f", "rawvideo", "-",
            ])
            self.assertEqual(command["video_eval"][1:4], ["--nv12-stream", "-", "--out"])
            self.assertEqual(command["video_eval"][5:],
                             ["--fps", "29.97", "--select-frame", "7", "--detector-mode", "pose"])
            self.assertEqual(Path(command["events_json"]).parent, Path(command["video_eval"][4]))
            self.assertEqual(Path(command["summary_json"]), Path(command["video_eval"][4]) / "summary.json")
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
                    "mode": mode, "selected_track_id": 1, "stall_injected": mode == "stall300",
                    "false_authorizations": int(mode == "skip2"),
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
        self.output.mkdir()
        artifact = self.output / "summary.json"
        command = {
            "clip_id": "one", "category": "crossing", "modes": MODES, "select_frame": 7,
            "ffmpeg": producer,
            "video_eval": [sys.executable, "-B", "-c", consumer, str(artifact), "1"],
            "summary_json": str(artifact), "events_json": str(self.output / "events.json"),
        }
        with patch.object(batch_p3_eval, "run_pipeline", wraps=batch_p3_eval.run_pipeline) as pipeline:
            self.assertFalse(batch_p3_eval.run_batch([command], {}, self.output))
            pipeline.assert_called_once_with(command)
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
