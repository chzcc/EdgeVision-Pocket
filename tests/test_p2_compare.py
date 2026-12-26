import csv
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock, Mock


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/p2/compare.py"
spec = importlib.util.spec_from_file_location("p2_compare", SCRIPT)
compare = importlib.util.module_from_spec(spec)
spec.loader.exec_module(compare)


def person(x=0, width=100, score=0.35):
    return compare.detection(0, [x, 0, x + width, 100], score)


class ComparisonTest(unittest.TestCase):
    def test_inclusive_iou_and_below_threshold(self):
        reference = [person()]
        result = compare.compare_persons(reference, [person(width=98)])
        self.assertEqual(result["pairs"][0]["iou"], 0.98)
        result = compare.compare_persons(reference, [person(width=97)])
        self.assertEqual(result["pairs"], [])
        self.assertEqual(result["unmatched_reference"][0]["nearest_other_iou"], 0.97)
        self.assertEqual(result["unmatched_custom"][0]["index"], 0)

    def test_one_to_one_matching_reassigns_competing_boxes(self):
        result = compare.compare_persons([person(), person(1)], [person(), person(-1)])
        self.assertEqual([p["custom_index"] for p in result["pairs"]], [1, 0])
        result = compare.compare_persons([person()], [person(), person()])
        self.assertEqual(len(result["unmatched_custom"]), 1)
        self.assertEqual(compare.compare_persons([], [person()])["unmatched_custom"][0]["nearest_other_iou"], None)
        self.assertEqual(compare.box_iou([0, 0, 0, 0], [0, 0, 0, 0]), 0)

    def test_reference_import_and_nms_override(self):
        cwd = Path.cwd()
        with tempfile.TemporaryDirectory() as directory:
            script = Path(directory) / "ultralytics_yolo11.py"
            script.write_text(
                "import os\n"
                "import_dir = os.getcwd()\n"
                "class YoloV11:\n"
                "    def __init__(self, opt):\n"
                "        self.score_thres = self.nms_thresh = opt.score_thres\n"
                "    def set_scheduling_params(self, **kwargs): pass\n",
                encoding="utf-8",
            )
            model, module = compare.load_reference(script, script)
            self.assertEqual(Path(module.import_dir), script.parent)
            self.assertEqual(Path.cwd(), cwd)
            self.assertEqual((model.score_thres, model.nms_thresh), (0.35, 0.45))

    def test_same_input_class_filter_and_csv_audit(self):
        image = Mock(shape=(480, 640, 3))
        image.copy.return_value = Mock(shape=image.shape)
        official, custom = Mock(), Mock()
        official.post_process.return_value = ([[0, 0, 100, 100], [0, 0, 50, 50]], [0, 1], [0.35, 0.9])
        custom.detect_image.return_value = {
            "persons": [person(score=0.36)], "timing_ms": dict.fromkeys(compare.TIMING_STAGES, 1.0),
        }
        result = compare.compare_image(official, custom, image)
        official.pre_process.assert_called_once_with(image.copy.return_value)
        custom.detect_image.assert_called_once_with(image.copy.return_value)
        self.assertEqual(result["status"], "pass")
        self.assertEqual(len(result["reference_persons"]), 1)
        self.assertAlmostEqual(result["pairs"][0]["score_delta_custom_minus_reference"], 0.01)
        custom.detect_image.return_value["persons"] = []
        failed = compare.compare_image(official, custom, image)
        self.assertEqual(failed["status"], "fail")
        with tempfile.TemporaryDirectory() as directory:
            cwd = Path.cwd()
            try:
                os.chdir(directory)
                compare.write_csv([result, failed])
                with open("compare.csv", encoding="utf-8", newline="") as stream:
                    rows = list(csv.DictReader(stream))
                self.assertEqual(json.loads(rows[1]["unmatched_reference"]), failed["unmatched_reference"])
            finally:
                os.chdir(cwd)

    def test_fixed_sample_plan_and_fallback(self):
        kite = MagicMock(shape=(720, 1280, 3))
        cv2, np = Mock(), MagicMock()
        for negatives, empty_count in (({}, 8), ({0: Mock(), 1: Mock()}, 6)):
            samples = list(compare.fixed_samples(kite, negatives, cv2, np))
            self.assertEqual(len(samples), 30)
            self.assertEqual(len({item[0] for item in samples}), 30)
            categories = [item[1] for item in samples]
            self.assertEqual(categories.count("empty"), empty_count)
            self.assertEqual(categories.count("occlusion"), 5)
            self.assertEqual(categories.count("distance"), 6)
            self.assertEqual(categories.count("crop"), 5)
            self.assertEqual(categories.count("aspect"), 5)
        self.assertEqual(compare.quantiles(range(1, 31)), {"n": 30, "p50": 15, "p95": 29, "p99": 30})


if __name__ == "__main__":
    unittest.main()
