"""Compare the board's official YOLO11 sample with detect.py on 30 fixed BGR inputs."""

import argparse
import csv
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
from time import perf_counter_ns


DEMO_ROOT = Path("/app/pydev_demo")
REFERENCE_DIR = DEMO_ROOT / "02_detection_sample/02_ultralytics_yolo11"
MODEL_NAME = "yolo11n_detect_bayese_640x640_nv12.bin"
NEGATIVE_IMAGES = (
    DEMO_ROOT / "05_open_instance_seg_sample/01_yolo_world/dog.jpeg",
    DEMO_ROOT / "01_classification_sample/02_mobilenetv2/zebra_cls.jpg",
)
SCORE_THRESHOLD = 0.35
NMS_THRESHOLD = 0.45
MIN_IOU = 0.98
EXPECTED_CASES = 30
TIMING_STAGES = ("preprocess", "bpu", "readback", "postprocess")


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def file_identity(path):
    return {"path": str(path), "sha256": sha256(path.read_bytes())}


def read_image(path, cv2, np):
    data = path.read_bytes()
    bgr = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
    if bgr is None:
        raise ValueError(f"OpenCV could not decode {path}")
    return bgr, {"path": str(path), "sha256": sha256(data)}


def fixed_samples(kite, negatives, cv2, np):
    """Yield IDs, tags, JSON-ready affine/crop parameters and uint8 BGR images."""
    height, width = kite.shape[:2]
    yield "kite", "source", {"operation": "identity"}, kite

    background = [127, 127, 127]
    for scale in (25, 35, 50, 65, 80, 90):
        size = (max(1, width * scale // 100), max(1, height * scale // 100))
        resized = cv2.resize(kite, size, interpolation=cv2.INTER_AREA)
        x, y = (width - size[0]) // 2, (height - size[1]) // 2
        bgr = np.full_like(kite, 127)
        bgr[y:y + size[1], x:x + size[0]] = resized
        yield f"far-{scale}", "distance", {
            "operation": "center_resize_on_canvas", "canvas_wh": [width, height],
            "size_wh": list(size), "origin_xy": [x, y], "fill_bgr": background,
            "interpolation": "INTER_AREA",
        }, bgr

    for target_w, target_h in ((640, 640), (960, 540), (540, 960), (853, 479), (479, 853)):
        bgr = cv2.resize(kite, (target_w, target_h), interpolation=cv2.INTER_LINEAR)
        yield f"aspect-{target_w}x{target_h}", "aspect", {
            "operation": "resize", "size_wh": [target_w, target_h],
            "interpolation": "INTER_LINEAR",
        }, bgr

    for label, rect in (
        ("left", (0, 0, 65, 100)), ("right", (35, 0, 100, 100)),
        ("upper", (0, 0, 100, 65)), ("lower", (0, 35, 100, 100)),
        ("near-center", (20, 20, 80, 80)),
    ):
        left, top, right, bottom = rect
        x1, y1, x2, y2 = width * left // 100, height * top // 100, width * right // 100, height * bottom // 100
        yield f"crop-{label}", "crop", {
            "operation": "crop", "rect_xyxy": [x1, y1, x2, y2],
        }, kite[y1:y2, x1:x2]

    for label, rect in (
        ("middle-row", (0, 42, 100, 57)), ("lower-row", (0, 67, 100, 83)),
        ("left-column", (10, 0, 28, 100)), ("middle-column", (41, 0, 61, 100)),
        ("lower-center", (25, 50, 75, 95)),
    ):
        left, top, right, bottom = rect
        x1, y1, x2, y2 = width * left // 100, height * top // 100, width * right // 100, height * bottom // 100
        bgr = kite.copy()
        bgr[y1:y2, x1:x2] = background
        yield f"mask-{label}", "occlusion", {
            "operation": "mask", "rect_xyxy": [x1, y1, x2, y2], "fill_bgr": background,
        }, bgr

    for index, (target_w, target_h, color) in enumerate((
        (640, 640, (0, 0, 0)), (640, 640, (127, 127, 127)),
        (960, 540, (255, 255, 255)), (540, 960, (51, 91, 126)),
        (853, 479, (21, 50, 92)), (479, 853, (230, 207, 177)),
        (640, 480, (105, 35, 12)), (480, 640, (181, 125, 20)),
    )):
        source = negatives.get(index - 6)
        if source is not None:
            yield f"negative-board-{index - 5}", "negative_candidate", {"operation": "identity"}, source
            continue
        bgr = np.empty((target_h, target_w, 3), dtype=np.uint8)
        bgr[:] = color
        yield f"empty-{index + 1}", "empty", {
            "operation": "solid_color", "size_wh": [target_w, target_h],
            "fill_bgr": list(color),
        }, bgr


def box_iou(a, b):
    def area(x1, y1, x2, y2):
        return max(0.0, x2 - x1) * max(0.0, y2 - y1)

    overlap = area(max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3]))
    union = area(*a) + area(*b) - overlap
    return overlap / union if union > 0 else 0.0


def compare_persons(reference, custom):
    overlaps = [[box_iou(a["xyxy"], b["xyxy"]) for b in custom] for a in reference]
    candidates = [
        sorted(
            (j for j, iou in enumerate(row) if iou >= MIN_IOU),
            key=lambda j: (-row[j], j),
        )
        for row in overlaps
    ]
    owners = {}

    def assign(i, seen):
        for j in candidates[i]:
            if j in seen:
                continue
            seen.add(j)
            if j not in owners or assign(owners[j], seen):
                owners[j] = i
                return True
        return False

    # Augmenting paths preserve the largest feasible pair count when boxes compete.
    for i in range(len(reference)):
        assign(i, set())

    pairs = []
    for j, i in sorted(owners.items(), key=lambda item: item[1]):
        pairs.append({
            "reference_index": i, "custom_index": j, "iou": overlaps[i][j],
            "xyxy_delta_custom_minus_reference": [
                b - a for a, b in zip(reference[i]["xyxy"], custom[j]["xyxy"])
            ],
            "score_delta_custom_minus_reference": custom[j]["score"] - reference[i]["score"],
        })

    def unmatched(index, choices):
        nearest = max(range(len(choices)), key=choices.__getitem__, default=None)
        return {
            "index": index, "nearest_other_index": nearest,
            "nearest_other_iou": choices[nearest] if nearest is not None else None,
        }

    matched_reference = set(owners.values())
    return {
        "pairs": pairs,
        "unmatched_reference": [
            unmatched(i, overlaps[i]) for i in range(len(reference)) if i not in matched_reference
        ],
        "unmatched_custom": [
            unmatched(j, [row[j] for row in overlaps]) for j in range(len(custom)) if j not in owners
        ],
    }


def detection(class_id, xyxy, score):
    coords = [float(value) for value in xyxy]
    confidence = float(score)
    if len(coords) != 4 or not all(math.isfinite(x) for x in (*coords, confidence)):
        raise ValueError("non-finite or malformed detection")
    return {
        "class_id": int(class_id), "xyxy": coords, "score": confidence,
        "score_minus_threshold": confidence - SCORE_THRESHOLD,
    }


def load_reference(reference_path, model_path):
    # The vendor module resolves utils from cwd/../.. during import.
    spec = importlib.util.spec_from_file_location("p2_official_yolo11", reference_path)
    module = importlib.util.module_from_spec(spec)
    previous_dir = Path.cwd()
    try:
        os.chdir(reference_path.parent)
        spec.loader.exec_module(module)
    finally:
        os.chdir(previous_dir)
    model = module.YoloV11(argparse.Namespace(model_path=str(model_path), score_thres=SCORE_THRESHOLD))
    model.nms_thresh = NMS_THRESHOLD
    model.set_scheduling_params(priority=0, bpu_cores=[0])
    return model, module


def reference_detect(model, bgr):
    height, width = bgr.shape[:2]
    start = perf_counter_ns()
    tensor = model.pre_process(bgr)
    prepared = perf_counter_ns()
    outputs = model.forward(tensor)
    read = perf_counter_ns()
    boxes, ids, scores = model.post_process(outputs, width, height)
    finished = perf_counter_ns()
    persons = [
        detection(cls, box, score)
        for box, cls, score in zip(boxes, ids, scores, strict=True) if cls == 0
    ]
    return persons, {
        "preprocess": (prepared - start) / 1e6,
        "forward_including_readback": (read - prepared) / 1e6,
        "postprocess": (finished - read) / 1e6,
    }


def compare_image(model, custom_detector, bgr):
    reference, official_ms = reference_detect(model, bgr.copy())
    result = custom_detector.detect_image(bgr.copy())
    custom = [detection(item["class_id"], item["xyxy"], item["score"]) for item in result["persons"]]
    unexpected = [item for item in custom if item["class_id"] != 0]
    custom = [item for item in custom if item["class_id"] == 0]
    details = compare_persons(reference, custom)
    passed = not (details["unmatched_reference"] or details["unmatched_custom"] or unexpected)
    return {
        "status": "pass" if passed else "fail",
        "reference_persons": reference, "custom_persons": custom, "unexpected_custom_classes": unexpected,
        **details,
        "official_ms": official_ms,
        "custom_ms": {name: float(result["timing_ms"][name]) for name in TIMING_STAGES},
    }


def quantiles(values):
    ordered = sorted(values)
    if not ordered:
        return {"n": 0, "p50": None, "p95": None, "p99": None}
    return {"n": len(ordered), **{
        f"p{p}": ordered[math.ceil(p * len(ordered) / 100) - 1] for p in (50, 95, 99)
    }}


def write_csv(rows):
    fields = (
        "sample_id", "category", "source", "transform", "width", "height", "bgr_sha256",
        "status", "error", "reference_persons", "custom_persons", "unexpected_custom_classes",
        "pairs", "unmatched_reference", "unmatched_custom", "official_ms", "custom_ms",
    )
    with Path("compare.csv").open("x", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({
                key: json.dumps(value, separators=(",", ":"), allow_nan=False)
                if isinstance(value, (list, dict)) else value
                for key, value in row.items()
            })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference-dir", type=Path, default=REFERENCE_DIR)
    parser.add_argument("--model-path", type=Path)
    parser.add_argument("--kite", type=Path)
    args = parser.parse_args()
    if any(Path(name).exists() for name in ("compare.csv", "compare-summary.json")):
        parser.error("use a new output directory for each run")

    import cv2
    import numpy as np
    from detect import PersonDetector

    reference_path = (args.reference_dir / "ultralytics_yolo11.py").resolve()
    model_path = (args.model_path or args.reference_dir / MODEL_NAME).resolve()
    model_identity = file_identity(model_path)
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    kite, kite_identity = read_image((args.kite or args.reference_dir / "kite.jpg").resolve(), cv2, np)
    negatives, negative_identities, missing_negatives = {}, {}, []
    for index, path in enumerate(NEGATIVE_IMAGES):
        if path.is_file():
            negatives[index], negative_identities[index] = read_image(path, cv2, np)
        else:
            missing_negatives.append(str(path))

    reference, official = load_reference(reference_path, model_path)
    custom = PersonDetector(model_path=str(model_path))
    rows = []
    for sample_id, category, transform, image in fixed_samples(kite, negatives, cv2, np):
        bgr = np.ascontiguousarray(image)
        height, width = bgr.shape[:2]
        source = kite_identity
        if category == "empty":
            source = None
        elif category == "negative_candidate":
            source = negative_identities[int(sample_id.rsplit("-", 1)[1]) - 1]
        row = {
            "sample_id": sample_id, "category": category, "source": source, "transform": transform,
            "width": width, "height": height, "bgr_sha256": sha256(bgr.tobytes()),
        }
        try:
            row.update(compare_image(reference, custom, bgr))
        except Exception as error:
            row.update(status="error", error=f"{type(error).__name__}: {error}")
        rows.append(row)

    failed = [row["sample_id"] for row in rows if row["status"] != "pass"]
    reference_boxes = sum(len(row.get("reference_persons", [])) for row in rows)
    unique_images = len({(row["width"], row["height"], row["bgr_sha256"]) for row in rows})
    passed = len(rows) == unique_images == EXPECTED_CASES and not failed and reference_boxes > 0
    summary = {
        "pass": passed, "sample_count": len(rows), "expected_sample_count": EXPECTED_CASES,
        "distinct_bgr_images": unique_images, "failed_sample_ids": failed,
        "paired_boxes": sum(len(row.get("pairs", [])) for row in rows),
        "unmatched_reference_boxes": sum(len(row.get("unmatched_reference", [])) for row in rows),
        "unmatched_custom_boxes": sum(len(row.get("unmatched_custom", [])) for row in rows),
        "reference_person_boxes": reference_boxes,
        "min_paired_iou": min((pair["iou"] for row in rows for pair in row.get("pairs", [])), default=None),
        "class_id": 0, "score_threshold": SCORE_THRESHOLD, "nms_threshold": NMS_THRESHOLD,
        "min_required_iou": MIN_IOU, "model": model_identity,
        "official_sources": [
            file_identity(Path(module.__file__).resolve())
            for module in (official, official.preprocess, official.postprocess, official.common, official.draw)
        ],
        "custom_source": file_identity(Path(__file__).resolve().with_name("detect.py")),
        "comparison_source": file_identity(Path(__file__).resolve()),
        "opencv_version": cv2.__version__, "numpy_version": np.__version__,
        "negative_candidates_unavailable": missing_negatives,
        "sample_scope": (
            "22 views derived from the board kite image and 8 synthetic empty fields or board "
            "negative candidates. These are regression inputs, not 30 independent real scenes. "
            "Board negative candidates have no manual ground truth in this script."
        ),
        "bgr_hash_description": "SHA-256 of contiguous uint8 BGR bytes in HWC order",
        "official_ms": {
            name: quantiles([row["official_ms"][name] for row in rows if "official_ms" in row])
            for name in ("preprocess", "forward_including_readback", "postprocess")
        },
        "custom_ms": {
            name: quantiles([row["custom_ms"][name] for row in rows if "custom_ms" in row])
            for name in TIMING_STAGES
        },
    }
    write_csv(rows)
    with Path("compare-summary.json").open("x", encoding="utf-8") as output:
        json.dump(summary, output, indent=2, allow_nan=False)
        output.write("\n")
    print(f"Comparison {'PASS' if passed else 'FAIL'} on {len(rows)} samples. See compare-summary.json.")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
