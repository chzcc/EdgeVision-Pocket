"""Evaluate labeled P7-A focus captures with a single Laplacian threshold."""

import argparse
import csv
import json
import math
import re
import statistics
from itertools import chain
from pathlib import Path


FIELDS = (
    "frame_id", "pts_ns", "distance_m", "label",
    "laplacian_var", "tenengrad", "low_texture", "cpu_us",
)
DISTANCES = {"0.5": 0.5, "1": 1, "2": 2, "3": 3}
LABELS = ("sharp", "blur", "low_texture")


def read_samples(root):
    paths = sorted(root.rglob("samples.csv"))
    if not paths:
        raise ValueError(f"no samples.csv found under {root}")
    samples = []
    for path in paths:
        with path.open(encoding="utf-8", newline="") as source:
            reader = csv.reader(source, strict=True)
            if next(reader, None) != list(FIELDS):
                raise ValueError(f"{path}: unexpected CSV header")
            for row in reader:
                try:
                    if len(row) != len(FIELDS):
                        raise ValueError("wrong number of columns")
                    frame_id, pts_ns, distance, label, var, tenengrad, low_texture, cpu_us = row
                    if not all(re.fullmatch(r"[0-9]+", value) for value in (frame_id, pts_ns)):
                        raise ValueError("invalid frame_id or pts_ns")
                    if distance not in DISTANCES or label not in LABELS:
                        raise ValueError("invalid distance_m or label")
                    if low_texture not in ("0", "1", "false", "true"):
                        raise ValueError("invalid low_texture flag")
                    if not all(math.isfinite(float(value)) for value in
                               (frame_id, pts_ns, var, tenengrad, cpu_us)):
                        raise ValueError("non-finite numeric value")
                except ValueError as error:
                    raise ValueError(f"{path}:{reader.line_num}: {error}") from error
                samples.append(dict(zip(FIELDS, row)))
    return samples


def find_threshold(sharp, blur):
    scores = sorted(chain(((value, True) for value in sharp), ((value, False) for value in blur)))
    values = sorted(set(value for value, _ in scores))
    candidates = set(values)
    candidates.update(statistics.mean((lo, hi)) for lo, hi in zip(values, values[1:]))
    candidates.add(statistics.mean(sharp + blur))
    above_maximum = math.nextafter(values[-1], math.inf)
    if math.isfinite(above_maximum):
        candidates.add(above_maximum)

    index, tp, tn = 0, len(sharp), 0
    best = (-1, -1)
    for threshold in sorted(candidates):
        while index < len(scores) and scores[index][0] < threshold:
            if scores[index][1]:
                tp -= 1
            else:
                tn += 1
            index += 1
        score = (tp * len(blur) + tn * len(sharp), tn)
        if score > best:
            best = score
            best_threshold = threshold
    return best_threshold


def confusion(sharp, blur, threshold):
    tp = sum(value >= threshold for value in sharp)
    tn = sum(value < threshold for value in blur)
    return tp, len(sharp) - tp, len(blur) - tn, tn


def balanced_accuracy(tp, fn, fp, tn):
    if tp + fn and tn + fp:
        return (tp / (tp + fn) + tn / (tn + fp)) / 2
    return None


def median(values):
    if not values:
        return None
    ordered = sorted(values)
    return statistics.mean(ordered[(len(ordered) - 1) // 2:len(ordered) // 2 + 1])


def evaluate(samples):
    groups = {distance: {label: [] for label in LABELS} for distance in DISTANCES}
    for row in samples:
        groups[row["distance_m"]][row["label"]].append(float(row["laplacian_var"]))
    sharp = [value for group in groups.values() for value in group["sharp"]]
    blur = [value for group in groups.values() for value in group["blur"]]
    if not sharp or not blur:
        raise ValueError("both sharp and blur samples are required")

    threshold = find_threshold(sharp, blur)
    tp, fn, fp, tn = confusion(sharp, blur, threshold)
    covered, shortfall = [], []
    per_distance = {}
    for distance, group in groups.items():
        sharp_at_distance = group["sharp"]
        blur_at_distance = group["blur"]
        (covered if any(group.values()) else shortfall).append(DISTANCES[distance])
        per_distance[distance] = {
            "sharp_count": len(sharp_at_distance),
            "blur_count": len(blur_at_distance),
            "low_texture_count": len(group["low_texture"]),
            "balanced_accuracy": balanced_accuracy(*confusion(sharp_at_distance, blur_at_distance, threshold)),
            "sharp_median_var": median(sharp_at_distance),
            "blur_median_var": median(blur_at_distance),
        }
    return {
        "threshold": threshold,
        "tp": tp, "fn": fn, "fp": fp, "tn": tn,
        "balanced_accuracy": balanced_accuracy(tp, fn, fp, tn),
        "false_reject_rate": fn / len(sharp),
        "low_texture_count": len(samples) - len(sharp) - len(blur),
        "total_samples": len(samples),
        "avg_cpu_us": statistics.mean(float(row["cpu_us"]) for row in samples),
        "distances_covered": covered,
        "distance_shortfall": shortfall,
        "sample_requirement_met": len(sharp) >= 30 and len(blur) >= 30 and len(covered) == len(DISTANCES),
        "per_distance_stats": per_distance,
    }


def write_results(out, samples, summary):
    out.mkdir(parents=True, exist_ok=True)
    with (out / "focus.csv").open("w", encoding="utf-8", newline="") as destination:
        writer = csv.DictWriter(destination, (*FIELDS, "predicted", "correct"))
        writer.writeheader()
        for row in samples:
            if row["label"] == "low_texture":
                writer.writerow(row)
                continue
            predicted = "sharp" if float(row["laplacian_var"]) >= summary["threshold"] else "blur"
            writer.writerow({**row, "predicted": predicted, "correct": int(row["label"] == predicted)})
    (out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-dir", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    try:
        samples = read_samples(args.input_dir)
        summary = evaluate(samples)
        write_results(args.out, samples, summary)
    except (OSError, ValueError, csv.Error) as error:
        parser.exit(1, f"{parser.prog}: {error}\n")


if __name__ == "__main__":
    main()
