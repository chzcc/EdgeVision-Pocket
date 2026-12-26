#!/usr/bin/env python3
"""Evaluate same-band camera stabilization residuals from a CSV recording."""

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


def load_csv(path: Path, columns: tuple[str, str, str]) -> tuple[list[float], list[float], list[float]]:
    try:
        handle = path.open("r", newline="", encoding="utf-8-sig")
    except OSError as exc:
        raise InputError(str(exc)) from exc
    with handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None or any(name not in reader.fieldnames for name in columns):
            raise InputError(f"CSV must contain columns: {', '.join(columns)}")
        times, base, cam = [], [], []
        for line, row in enumerate(reader, 2):
            try:
                values = [float(row[name]) for name in columns]
            except (TypeError, ValueError) as exc:
                raise InputError(f"line {line}: missing or non-numeric value") from exc
            if not all(math.isfinite(value) for value in values):
                raise InputError(f"line {line}: values must be finite")
            times.append(values[0]); base.append(values[1]); cam.append(values[2])
    if len(times) < 3:
        raise InputError("at least 3 samples are required")
    if any(b <= a for a, b in zip(times, times[1:])):
        raise InputError("timestamps must be strictly increasing")
    return times, base, cam


def lowpass(values: list[float], times: list[float], cutoff_hz: float) -> list[float]:
    result = [values[0]]
    for i in range(1, len(values)):
        dt = times[i] - times[i - 1]
        alpha = 1.0 - math.exp(-2.0 * math.pi * cutoff_hz * dt)
        result.append(result[-1] + alpha * (values[i] - result[-1]))
    return result


def rms(values: list[float]) -> float:
    return math.sqrt(sum(value * value for value in values) / len(values))


def evaluate(path: Path, time_col: str = "t_s", base_col: str = "base_deg",
             cam_col: str = "cam_deg", cutoff_hz: float = 0.5,
             min_input_rms: float = 1e-6) -> dict[str, object]:
    if not math.isfinite(cutoff_hz) or cutoff_hz <= 0:
        raise InputError("cutoff_hz must be positive and finite")
    if not math.isfinite(min_input_rms) or min_input_rms < 0:
        raise InputError("min_input_rms must be non-negative and finite")
    times, base, cam = load_csv(path, (time_col, base_col, cam_col))
    base_bias = sum(base) / len(base)
    cam_bias = sum(cam) / len(cam)
    base_centered = [x - base_bias for x in base]
    cam_centered = [x - cam_bias for x in cam]
    base_low = lowpass(base_centered, times, cutoff_hz)
    cam_low = lowpass(cam_centered, times, cutoff_hz)
    base_high = [x - lo for x, lo in zip(base_centered, base_low)]
    cam_high = [x - lo for x, lo in zip(cam_centered, cam_low)]
    input_rms, residual_rms = rms(base_high), rms(cam_high)
    if input_rms <= min_input_rms:
        raise InputError(f"base high-pass RMS {input_rms:.9g} <= min_input_rms {min_input_rms:.9g}")
    return {
        "ok": True, "samples": len(times), "band": "high_pass",
        "cutoff_hz": cutoff_hz, "rms_base_deg": input_rms,
        "rms_cam_deg": residual_rms, "residual_rms_ratio": residual_rms / input_rms,
        "absolute_tilt_p95_deg": percentile([abs(x) for x in cam_centered], 0.95),
        "slow_drift_deg": cam_low[-1] - cam_low[0],
        "static_bias_base_deg": base_bias, "static_bias_cam_deg": cam_bias,
        "threshold_met": residual_rms / input_rms <= 0.5,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--time-col", default="t_s")
    parser.add_argument("--base-col", default="base_deg")
    parser.add_argument("--cam-col", default="cam_deg")
    parser.add_argument("--cutoff-hz", type=float, default=0.5)
    parser.add_argument("--min-input-rms", type=float, default=1e-6)
    args = parser.parse_args()
    try:
        result = evaluate(args.csv, args.time_col, args.base_col, args.cam_col,
                          args.cutoff_hz, args.min_input_rms)
    except (InputError, OSError) as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, sort_keys=True))
        return 2
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())
