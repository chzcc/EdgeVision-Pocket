import contextlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import call, patch

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.field import measure_preview_record_iq as iq


def solid(rgb):
    return bytes(rgb) * (iq.WIDTH * iq.HEIGHT)


class MeasurePreviewRecordIqTests(unittest.TestCase):
    def test_grid_means_sample_only_interior_of_each_cell(self):
        frame = bytearray(solid([255, 0, 255]))
        expected = [[25, 75, 125], [30, 80, 130], [50, 100, 150], [55, 105, 155]]
        # For a 2x2 grid the patch rectangles are [128,256), [384,512) on X
        # and [72,144), [216,288) on Y. Split each patch into two equal colors.
        for index, (x, y) in enumerate(((128, 72), (384, 72), (128, 216), (384, 216))):
            first = bytes(code - 5 for code in expected[index]) * 64
            second = bytes(code + 5 for code in expected[index]) * 64
            for row in range(y, y + 72):
                offset = (row * iq.WIDTH + x) * 3
                frame[offset:offset + 128 * 3] = first + second
        self.assertEqual(iq.sample_patches(frame, (2, 2)), expected)
        with self.assertRaisesRegex(ValueError, "RGB bytes"):
            iq.sample_patches(frame[:-1], (2, 2))

    def test_equal_and_shifted_colors(self):
        preview = solid([40, 40, 40])
        result, patches = iq.measure(preview, preview, (4, 6), 5.0)
        self.assertTrue(result["passed"])
        self.assertEqual(result["consistency_mean_de"], 0.0)
        self.assertEqual(len(patches), 24)
        self.assertTrue(all(patch["delta_e_2000"] == 0.0 for patch in patches))

        result, patches = iq.measure(preview, solid([90, 50, 50]), (4, 6), 5.0)
        self.assertFalse(result["passed"])
        self.assertGreater(result["consistency_mean_de"], 5.0)
        self.assertGreater(result["mean_delta_c"], 0.0)
        self.assertAlmostEqual(result["consistency_mean_de"], result["max_delta_e"])
        self.assertEqual(patches[-1]["recording_rgb"], [90, 50, 50])

    def test_small_grid_and_black_frame(self):
        black = solid([0, 0, 0])
        for grid in ((1, 1), (1, 2), (16, 16)):
            with self.subTest(grid=grid):
                result, patches = iq.measure(black, black, grid, 0.0)
                self.assertTrue(result["passed"])
                self.assertEqual(result["consistency_mean_de"], 0.0)
                self.assertEqual(len(patches), grid[0] * grid[1])

    def test_ffprobe_parses_stream_and_missing_or_unknown_vui(self):
        metadata = {"codec_name": "h264", "width": 1920, "height": 1080, "pix_fmt": "yuv420p",
                    "color_range": "tv", "color_space": "smpte170m", "color_transfer": "smpte170m",
                    "color_primaries": "smpte170m"}
        self.assertEqual(iq.parse_ffprobe(json.dumps({"streams": [metadata]})), metadata)
        result = iq.parse_ffprobe(b'{"streams":[{"codec_name":"h264","color_space":"unknown"}]}')
        self.assertIsNone(result["color_range"])
        self.assertIsNone(result["color_transfer"])
        self.assertEqual(result["color_space"], "unknown")
        for data in (b"not-json", b'{"streams":[]}', b'{"streams":[null]}'):
            with self.subTest(data=data), self.assertRaises(ValueError):
                iq.parse_ffprobe(data)

    def test_cli_offline_writes_all_four_reports(self):
        frame = solid([36, 91, 144])
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            preview = directory / "preview asset.jpg"
            recording = directory / "recording.h264"
            preview.touch()
            recording.touch()
            metadata = b'{"streams":[{"codec_name":"h264","color_space":"bt709","color_range":"tv"}]}'
            output = directory / "reports"
            args = ["--preview-jpg", str(preview), "--recording-h264", str(recording), "--out", str(output),
                    "--grid", "2x2"]
            with patch.object(iq.subprocess, "run", side_effect=[
                    subprocess.CompletedProcess([], 0, metadata),
                    subprocess.CompletedProcess([], 0, frame), subprocess.CompletedProcess([], 0, frame),
            ]) as run, contextlib.redirect_stdout(io.StringIO()) as stdout:
                self.assertEqual(iq.main(args), 0)
            self.assertIn("0.000000 (PASS)", stdout.getvalue())
            self.assertEqual(run.call_args_list, [
                call(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                      "stream=" + ",".join(iq.STREAM_FIELDS), "-of", "json", str(recording)],
                     check=True, capture_output=True, timeout=30),
                *[call(["ffmpeg", "-v", "error", "-i", str(source), "-vf", "scale=640:360:flags=area",
                        "-frames:v", "1", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
                       check=True, capture_output=True, timeout=30) for source in (preview, recording)],
            ])
            self.assertEqual({path.name for path in output.iterdir()}, {
                "IQ_REPORT.json", "IQ_REPORT.md", "PREVIEW_RECORD_IQ.json", "PREVIEW_RECORD_IQ.md",
            })
            report = json.loads((output / "PREVIEW_RECORD_IQ.json").read_text(encoding="utf-8"))
            self.assertEqual(report["vui"]["color_space"], "bt709")
            self.assertEqual(report["preview_jpg"], str(preview))
            self.assertEqual(report["recording_h264"], str(recording))
            self.assertIsNone(report["profile"])
            self.assertEqual(report["max_delta_e"], 0.0)
            self.assertEqual(report["patches"][0], {"row": 1, "col": 1, "preview_rgb": [36, 91, 144],
                                                    "recording_rgb": [36, 91, 144], "delta_e_2000": 0.0})
            self.assertIn("bt709", (output / "PREVIEW_RECORD_IQ.md").read_text(encoding="utf-8"))
            self.assertTrue(json.loads((output / "IQ_REPORT.json").read_text(encoding="utf-8"))["passed"])

    def test_app15_and_nearest_recording_packet_drive_sync_metadata_and_decode(self):
        frame = solid([36, 91, 144])
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            preview = directory / "preview.jpg"
            recording = directory / "clip.h264"
            recording.touch()
            with preview.open("wb") as stream:
                stream.write(b"\xff\xd8\xff\xe0\x00\x04xx\xff\xef\x00\x11"
                             + iq.JPEG_PTS_TAG + (1_000_000_000).to_bytes(8, "big") + b"\xff\xd9")
            self.assertEqual(iq.match_capture_timestamp(preview, recording), (0, {"capture_ts_ns": 1_000_000_000}))
            sidecar = recording.with_suffix(".pts.csv")
            sidecar.write_text("frame_id,capture_mono_ns,vpu_pts_us,packet_bytes\n"
                               "1,600000000,0,5\n2,840000000,240000,5\n", encoding="utf-8")
            with patch.object(iq.subprocess, "run", side_effect=[
                    subprocess.CompletedProcess([], 0, b'{"streams":[{"codec_name":"h264"}]}'),
                    subprocess.CompletedProcess([], 0, frame), subprocess.CompletedProcess([], 0, frame),
            ]) as run, contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(iq.main(["--preview-jpg", str(preview), "--recording-h264", str(recording),
                                          "--out", str(directory)]), 0)
            self.assertIn("select=eq(n\\,1),scale=640:360:flags=area", run.call_args.args[0])
            report = json.loads((directory / "PREVIEW_RECORD_IQ.json").read_text(encoding="utf-8"))
            self.assertEqual(report["capture_ts_ns"], 1_000_000_000)
            self.assertEqual(report["pts_delta_ms"], -160.0)
            self.assertTrue(report["sync_warning"])
            self.assertIn("sync_warning — true", (directory / "PREVIEW_RECORD_IQ.md").read_text(encoding="utf-8"))
            sidecar.write_text("capture_mono_ns\n1150000000\n", encoding="utf-8")
            self.assertFalse(iq.match_capture_timestamp(preview, recording)[1]["sync_warning"])
            preview.write_bytes(b"\xff\xd8\xff\xef\x00\x11EP-PTS\x00")
            self.assertEqual(iq.match_capture_timestamp(preview, recording), (0, {}))

    def test_atomic_replace_failure_preserves_old_report_and_removes_temp(self):
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "PREVIEW_RECORD_IQ.json"
            output.write_bytes(b"old")
            with patch.object(iq.os, "replace", side_effect=OSError("replace failed")) as replace:
                with self.assertRaisesRegex(OSError, "replace failed"):
                    iq.atomic_write(output, b"new")
            source, destination = replace.call_args.args
            self.assertEqual(source.parent, destination.parent)
            self.assertFalse(source.exists())
            self.assertEqual(output.read_bytes(), b"old")
            iq.atomic_write(output, b"new")
            self.assertEqual(output.read_bytes(), b"new")

    def test_rejects_traversal_and_invalid_grid_before_subprocess(self):
        args = ["--preview-jpg", "camera.jpg", "--recording-h264", "capture.h264", "--out", "reports"]
        with patch.object(iq.subprocess, "run") as run, contextlib.redirect_stderr(io.StringIO()) as stderr:
            self.assertEqual(iq.main([*args, "--out", "reports/../elsewhere"]), 1)
            self.assertEqual(iq.main([*args, "--preview-jpg", r"folder\..\camera.jpg"]), 1)
            for grid in ("0x6", "4x17", "4,6", "4x", "1x1x1"):
                with self.subTest(grid=grid), self.assertRaises(SystemExit) as error:
                    iq.main([*args, "--grid", grid])
                self.assertEqual(error.exception.code, 2)
            run.assert_not_called()
        self.assertIn("parent traversal rejected", stderr.getvalue())
        self.assertIn("grid must be RxC", stderr.getvalue())

    def test_studio_urls_must_be_http_origins(self):
        self.assertEqual(iq.parse_studio_url("http://127.0.0.1:8080").port, 8080)
        self.assertEqual(iq.parse_studio_url("https://studio.example/").hostname, "studio.example")
        self.assertEqual(iq.parse_studio_url("http://[::1]:8080").hostname, "::1")
        for url in ("127.0.0.1:8080", "file:///tmp/socket", "http://user@localhost", "http://localhost:0",
                    "http://localhost/a/../b", "http://localhost/%2e%2e", "http://localhost/?path=/frame.jpg"):
            with self.subTest(url=url), self.assertRaises(ValueError):
                iq.parse_studio_url(url)

    def test_live_capture_uses_only_work_order_endpoints(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            (directory / "old.h264").touch()
            recording = directory / "studio-test.h264"
            url = iq.parse_studio_url("http://127.0.0.1:8080")
            jpeg = b"\xff\xd8mock JPEG"

            def reply(_, endpoint, payload=None):
                if endpoint == "/api/status":
                    return {"recording": False}
                if endpoint == "/api/isp/profile":
                    return {}
                if endpoint == "/api/snapshot":
                    return jpeg
                if endpoint == "/api/record/start":
                    return {"recording": True}
                if endpoint == "/api/record/stop":
                    recording.touch()
                    return {"recording": False}
                if endpoint == "/api/recordings":
                    return [{"name": recording.name}] if recording.exists() else [{"name": "old.h264"}]
                raise AssertionError(f"unexpected endpoint: {endpoint}")

            with patch.object(iq, "studio_request", side_effect=reply) as request, patch.object(iq.time, "sleep"):
                preview, resolved = iq.capture_live(url, directory, "flat", 1.2, directory)
            self.assertEqual(resolved, recording)
            self.assertEqual(preview.read_bytes(), jpeg)
            self.assertEqual(request.call_args_list, [
                call(url, "/api/status"),
                call(url, "/api/isp/profile", {"profile": "flat"}),
                call(url, "/api/snapshot"),
                call(url, "/api/recordings"),
                call(url, "/api/record/start", {}),
                call(url, "/api/record/stop", {}),
                call(url, "/api/recordings"),
            ])

    def test_live_capture_refuses_to_interrupt_active_recording(self):
        url = iq.parse_studio_url("http://127.0.0.1:8080")
        with patch.object(iq, "studio_request", return_value={"recording": True}) as request:
            with self.assertRaisesRegex(ValueError, "already recording"):
                iq.capture_live(url, Path("unused"), None, 1.2, None)
        self.assertEqual(request.call_args_list, [call(url, "/api/status")])

    def test_live_recording_is_stopped_if_sleep_is_interrupted(self):
        url = iq.parse_studio_url("http://127.0.0.1:8080")
        with patch.object(iq, "studio_request", side_effect=[{"recording": False}, b"\xff\xd8", [],
                                                            {"recording": True}, {"recording": False}]) as request:
            with patch.object(iq.time, "sleep", side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
                iq.capture_live(url, Path("unused"), None, 1.2, None)
        self.assertEqual(request.call_args, call(url, "/api/record/stop", {}))

    def test_local_recordings_fallback_uses_a_new_file(self):
        url = iq.parse_studio_url("http://127.0.0.1:8080")
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            (directory / "old.h264").touch()
            recording = directory / "new.h264"

            def reply(_, endpoint, payload=None):
                if endpoint == "/api/status":
                    return {"recording": False}
                if endpoint == "/api/snapshot":
                    return b"\xff\xd8mock JPEG"
                if endpoint == "/api/record/start":
                    self.assertEqual(payload, {})
                    return {"recording": True}
                if endpoint == "/api/record/stop":
                    recording.touch()
                    return {"recording": False}
                self.assertEqual(endpoint, "/api/recordings")
                return []

            with patch.object(iq, "studio_request", side_effect=reply), patch.object(iq.time, "sleep"):
                _, resolved = iq.capture_live(url, directory, None, 1.2, directory)
            self.assertEqual(resolved, recording)

    def test_rejects_traversal_from_studio_reply(self):
        with self.assertRaisesRegex(ValueError, "parent traversal rejected"):
            iq.recording_from_reply({"path": "subdir/../recording.h264"}, Path("records"))


if __name__ == "__main__":
    unittest.main()
