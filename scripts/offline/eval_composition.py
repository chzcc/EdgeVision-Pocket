#!/usr/bin/env python3
"""Score 5 Hz eye-point composition samples from a CSV recording."""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path


class InputError(ValueError):
    pass


def percentile(values: list[float], p: float) -> float:
    if not values or not 0 < p <= 1:
        raise InputError("percentile requires samples and 0 < p <= 1")
    return sorted(values)[math.ceil(p * len(values)) - 1]


def boolean(value: str, field: str, line: int) -> bool:
    normalized = value.strip().lower()
    if normalized in {"1", "true", "yes"}:
        return True
    if normalized in {"0", "false", "no"}:
        return False
    raise InputError(f"line {line}: {field} must be 0/1 or true/false")


def evaluate(path: Path, sample_hz: float = 5.0, tolerance_x: float = 0.10,
             tolerance_y: float = 0.08) -> dict[str, object]:
    if not math.isfinite(sample_hz) or sample_hz <= 0:
        raise InputError("sample_hz must be positive and finite")
    if not (0 <= tolerance_x < 0.5 and 0 <= tolerance_y < 0.5):
        raise InputError("composition tolerances must be in [0, 0.5)")
    required = ("t_s", "expected_x", "expected_y", "observed_x", "observed_y",
                "frame_width", "frame_height", "latency_ms", "detected", "correct_id", "occluded")
    try:
        handle = path.open("r", newline="", encoding="utf-8-sig")
    except OSError as exc:
        raise InputError(str(exc)) from exc
    rows: list[dict[str, object]] = []
    with handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None or any(name not in reader.fieldnames for name in required):
            raise InputError("CSV missing required columns: " + ", ".join(required))
        previous = -math.inf
        previous_bucket = None
        for line, raw in enumerate(reader, 2):
            try:
                numeric = {key: float(raw[key]) for key in required[:8]}
            except (TypeError, ValueError) as exc:
                raise InputError(f"line {line}: missing or non-numeric value") from exc
            if not all(math.isfinite(value) for value in numeric.values()):
                raise InputError(f"line {line}: values must be finite")
            t = numeric["t_s"]
            if t <= previous:
                raise InputError(f"line {line}: timestamps must be strictly increasing")
            previous = t
            if numeric["frame_width"] <= 0 or numeric["frame_height"] <= 0 or numeric["latency_ms"] < 0:
                raise InputError(f"line {line}: invalid frame dimensions or latency")
            detected = boolean(raw["detected"], "detected", line)
            correct = boolean(raw["correct_id"], "correct_id", line)
            occluded = boolean(raw["occluded"], "occluded", line)
            bucket = math.floor((t + 1e-12) * sample_hz)
            if bucket == previous_bucket:
                continue
            previous_bucket = bucket
            rows.append({**numeric, "detected": detected, "correct_id": correct, "occluded": occluded})
    if not rows:
        raise InputError("no samples available")
    visible = [row for row in rows if not row["occluded"] and
               0 <= row["expected_x"] < row["frame_width"] and
               0 <= row["expected_y"] < row["frame_height"]]
    if not visible:
        raise InputError("no visible, in-frame planned eye-point samples")
    successes = 0
    for row in visible:
        if not row["detected"] or not row["correct_id"]:
            continue
        successes += int(
            abs(row["observed_x"] - row["expected_x"]) <= tolerance_x * row["frame_width"] and
            abs(row["observed_y"] - row["expected_y"]) <= tolerance_y * row["frame_height"] and
            0 <= row["observed_x"] < row["frame_width"] and
            0 <= row["observed_y"] < row["frame_height"])
    latencies = [float(row["latency_ms"]) for row in visible]
    return {"ok": True, "sample_hz": sample_hz, "sampled_rows": len(rows),
            "planned_occluded_excluded": len(rows) - len(visible), "visible_samples": len(visible),
            "composition_passes": successes, "composition_rate": successes / len(visible),
            "latency_ms": {"p50": percentile(latencies, 0.50),
                           "p95": percentile(latencies, 0.95), "p99": percentile(latencies, 0.99)}}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--sample-hz", type=float, default=5.0)
    parser.add_argument("--tolerance-x", type=float, default=0.10)
    parser.add_argument("--tolerance-y", type=float, default=0.08)
    args = parser.parse_args()
    try:
        result = evaluate(args.csv, args.sample_hz, args.tolerance_x, args.tolerance_y)
    except (InputError, OSError) as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, sort_keys=True))
        return 2
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())
