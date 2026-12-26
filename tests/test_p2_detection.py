"""Offline P2 tests. Synthetic tensors exercise the decoder without a BPU."""

from contextlib import ExitStack
import json
from pathlib import Path
import struct
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "p2"))
    import detect


def make_slot(seq=8, rx_ns=10_000_000_000, width=640, reserved=0):
    header = struct.pack("<8sQQQIIIIII8x", b"EVP2NV12", seq, rx_ns, 9876543210,
                         0xffffffff, width, 360, 345600, reserved, 0)
    return header + b"\x55" * 230400 + b"\x23\x91" * 57600


@unittest.skipIf(np is None, "P2 detection requires NumPy")
class DetectionTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)

    def test_live_payload_is_centered_without_chroma_swap(self):
        payload = make_slot()[64:]
        tensor, width, height = detect.prepare_nv12(payload)
        self.assertEqual((width, height), (640, 360))
        self.assertEqual(tensor.shape, (1, 960, 640, 1))
        self.assertTrue(tensor.flags.c_contiguous)
        self.assertEqual(tensor.dtype, np.uint8)
        rows = tensor[0, :, :, 0]
        self.assertTrue(np.all(rows[:140] == 125))
        self.assertTrue(np.all(rows[500:640] == 125))
        self.assertTrue(np.all(rows[640:710] == 128))
        self.assertTrue(np.all(rows[890:] == 128))
        self.assertEqual(rows[140:500].tobytes() + rows[710:890].tobytes(), payload)
        with self.assertRaises(ValueError):
            detect.prepare_nv12(payload[:-1])

    def test_image_and_nv12_paths_agree_on_640x360_input(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("OpenCV required for BGR input")
        bgr = np.random.default_rng(11).integers(0, 256, (360, 640, 3), dtype=np.uint8)
        i420 = cv2.cvtColor(bgr, cv2.COLOR_BGR2YUV_I420).ravel()
        uv = np.stack(np.split(i420[230400:], 2), axis=1)
        payload = i420[:230400].tobytes() + uv.tobytes()
        image_tensor, _, _ = detect.prepare_image(bgr)
        live_tensor, _, _ = detect.prepare_nv12(payload)
        np.testing.assert_array_equal(image_tensor, live_tensor)

    def test_vendor_output_order_person_filter_and_dfl(self):
        model = "yolo11n_detect_bayese_640x640_nv12"
        names = ["output0", "480", "494", "502", "516", "524"]
        outputs = {}
        for index, name in enumerate(names):
            grid = (80, 40, 20)[index // 2]
            channels = 80 if index % 2 == 0 else 64
            outputs[name] = np.full((1, grid, grid, channels), -50, np.float32)
        runtime = Mock(model_names=[model], input_names={model: ["images"]},
                       output_names={model: names},
                       output_quants={model: {name: SimpleNamespace(quant_type=0) for name in names}})
        runtime.run.return_value = {model: dict(reversed(list(outputs.items())))}
        with patch.dict(sys.modules, hbm_runtime=SimpleNamespace(HB_HBMRuntime=Mock(return_value=runtime))):
            detector = detect.PersonDetector()
        payload = make_slot()[64:]
        self.assertEqual(detector.detect_nv12(payload)["persons"], [])
        inputs = runtime.run.call_args.args[0]
        self.assertEqual(inputs[model]["images"].shape, (1, 960, 640, 1))
        runtime.set_scheduling_params.assert_called_once_with(priority={model: 0}, bpu_cores={model: [0]})
        for cls, box, x, y, score in [
            ("output0", "480", 20, 25, 3.0),
            ("output0", "480", 21, 25, 2.0),  # Overlap with the first box.
            ("494", "502", 30, 30, 1.0),
            ("516", "524", 1, 4, -0.62),  # Below 0.35.
        ]:
            outputs[cls][0, y, x, 0] = score
            outputs[box][0, y, x, [2, 19, 36, 53]] = 50
        outputs["516"][0, 10, 10, :2] = (1, 2)  # Another class wins.
        result = detector.detect_nv12(payload)
        self.assertEqual(set(result["timing_ms"]), {"preprocess", "bpu", "readback", "postprocess"})
        self.assertTrue(all(value >= 0 for value in result["timing_ms"].values()))
        persons = result["persons"]
        self.assertEqual([item["class_id"] for item in persons], [0, 0])
        self.assertEqual(persons[0]["xyxy"], [148, 40, 196, 104])
        self.assertEqual(persons[1]["xyxy"], [456, 300, 552, 360])
        np.testing.assert_allclose([item["score"] for item in persons], [0.952574, 0.731059], rtol=1e-6)
        json.dumps(result, allow_nan=False)
        outputs["524"] = outputs["524"][..., :63]
        runtime.run.return_value = {model: outputs}
        with self.assertRaisesRegex(ValueError, "output shape"):
            detector.detect_nv12(payload)

    def test_person_threshold_and_per_channel_scaling(self):
        params = SimpleNamespace(quant_type=1, axis=3, scale=[0.25, 0.5], zero_point=[2, 0])
        quant = detect.quant_params(params, 2)
        rows = np.array([[0, -1], [4, 1], [4, 2], [-1, -3]], dtype=np.int8)
        indices, logits = detect.select_person_logits(rows, quant, -0.5)
        np.testing.assert_array_equal(indices, [0, 1])
        np.testing.assert_array_equal(logits, [-0.5, 0.5])

    def test_nms_threshold_is_independent_of_confidence(self):
        boxes = np.array([[0, 0, 10, 10], [4, 0, 14, 10], [3, 0, 13, 10]])
        scores = np.array([0.9, 0.8, 0.7])
        self.assertEqual(detect.person_nms(boxes, scores, 0.45), [0, 1])

    def test_slot_layout_gap_and_malformed_header(self):
        self.assertEqual(detect.SLOT_BYTES, 345664)
        self.assertIsNone(detect.read_slot_bytes(bytes(345664), 0))
        frame = detect.read_slot_bytes(make_slot(), 5)
        self.assertEqual((frame.seq, frame.rx_ns, frame.timestamp_raw, frame.frame_id),
                         (8, 10_000_000_000, 9876543210, 0xffffffff))
        self.assertEqual(frame.payload, make_slot()[64:])
        self.assertIsNone(detect.read_slot_bytes(make_slot(), 8))
        for bad_slot in (make_slot(width=641), make_slot(reserved=1), make_slot(rx_ns=0),
                         make_slot(seq=4), b"INVALID!" + make_slot()[8:]):
            with self.assertRaises(ValueError):
                detect.read_slot_bytes(bad_slot, 5)

    def test_lock_contention_and_copy_ownership(self):
        path = self.directory / "latest.nv12"
        fcntl = SimpleNamespace(LOCK_SH=1, LOCK_NB=4, LOCK_UN=8, flock=Mock())
        with patch.dict(sys.modules, fcntl=fcntl), ExitStack() as stack:
            slot = detect.LatestSlot(path, stack)
            self.assertIsNone(slot.poll(0))
            path.write_bytes(make_slot())
            fcntl.flock.side_effect = [BlockingIOError, None, None]
            self.assertIsNone(slot.poll(0))
            frame = slot.poll(0)
            self.assertEqual([call.args[1] for call in fcntl.flock.call_args_list], [5, 5, 8])
            self.assertIsInstance(frame.payload, bytes)
            with self.assertRaises(TypeError):
                slot.mapping[64] = 1
        self.assertTrue(slot.mapping.closed)
        self.assertEqual(frame.payload, make_slot()[64:])

    def test_live_window_and_stall(self):
        for stopped in (False, True):
            with self.subTest(stopped=stopped):
                self.check_live_window(stopped)

    def check_live_window(self, stopped):
        model_path = self.directory / "model.bin"
        model_path.write_bytes(b"unit test metadata")
        detector = Mock(model_path=model_path, score_threshold=0.35, nms_iou=0.45)
        detector.detect_nv12.return_value = {
            "persons": [{"class_id": 0, "xyxy": [4, 5, 6, 7], "score": 0.9}],
            "timing_ms": dict.fromkeys(detect.STAGES, 1.0),
        }
        clock = [0]
        published = [(1, 1), (2, 2), (3, 3), (4, 4), (7, 5), (8, 6), (9, 7), (10, 8)]
        if stopped:
            published = published[:4]

        def poll(after_seq):
            if not published:
                return None
            seq, seconds = published.pop(0)
            self.assertGreater(seq, after_seq)
            clock[0] = seconds * 1_000_000_000
            return detect.Frame(seq, clock[0], 123, seq, b"payload")

        def sleep(seconds):
            clock[0] += round(seconds * 1e9)

        slot = SimpleNamespace(poll=poll)
        with patch.object(detect, "LatestSlot", return_value=slot), \
                patch.object(detect, "save_sample"), \
                patch.object(detect.time, "monotonic_ns", side_effect=lambda: clock[0]), \
                patch.object(detect.time, "sleep", side_effect=sleep):
            if stopped:
                with self.assertRaisesRegex(TimeoutError, "capture stream stopped"):
                    detect.live(detector, 4, self.directory)
            else:
                detect.live(detector, 4, self.directory)
        summary = json.loads((self.directory / "summary.json").read_text())
        rows = [json.loads(line) for line in (self.directory / "detections.jsonl").read_text().splitlines()]
        self.assertEqual(summary["warmup_frames"], 3)
        self.assertEqual(summary["window_start_ns"], 4_000_000_000)
        self.assertEqual(detector.detect_nv12.call_count, len(rows) + 3)
        if stopped:
            self.assertEqual(summary["status"], "incomplete")
            self.assertEqual([row["seq"] for row in rows], [4])
        else:
            self.assertEqual(summary["status"], "complete")
            self.assertEqual([row["seq"] for row in rows], [4, 7, 8, 9])
            self.assertEqual(summary["skipped_sequences"], 2)
            self.assertEqual(summary["fps"], 1)
            self.assertEqual(summary["samples"], {"first.jpg": 4, "middle.jpg": 8, "last.jpg": 9, "best.jpg": 4})
            self.assertEqual(summary["timing_ms"]["bpu"], {"p50": 1, "p95": 1, "p99": 1})


if __name__ == "__main__":
    unittest.main()
