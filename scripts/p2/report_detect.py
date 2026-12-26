#!/usr/bin/env python3
"""Recompute per-run detection and resource statistics from P2 board logs."""

import argparse
import csv
import json
import math
from pathlib import Path


CLK_TCK = 100
STAGES = ("preprocess", "bpu", "readback", "postprocess")
PROCESSES = ("detect", "capture")
FIELDS = ("uptime_s", "bpu0_ratio") + tuple(
    f"{process}_{field}" for process in PROCESSES for field in ("rss_kb", "utime", "stime")
)


def percentiles(values):
    ordered = sorted(values)
    return {f"p{p}": round(ordered[(p * len(ordered) + 99) // 100 - 1], 6)
            for p in (50, 95, 99)}


def resource_stats(rows):
    ratios = [row["bpu0_ratio"] for row in rows if row["bpu0_ratio"] is not None]
    result = {
        "samples": len(rows),
        "uptime_s": [rows[0]["uptime_s"], rows[-1]["uptime_s"]] if rows else None,
        "bpu0_ratio": {"samples": len(ratios), "mean": round(sum(ratios) / len(ratios), 3) if ratios else None,
                       "peak": max(ratios, default=None)},
    }
    for process in PROCESSES:
        rss = [row[f"{process}_rss_kb"] for row in rows if row[f"{process}_rss_kb"] is not None]
        ticks, elapsed, peaks = 0, 0.0, []
        for before, after in zip(rows, rows[1:]):
            fields = (f"{process}_utime", f"{process}_stime")
            if any(row[field] is None for row in (before, after) for field in fields):
                continue
            delta = sum(after[field] - before[field] for field in fields)
            seconds = after["uptime_s"] - before["uptime_s"]
            ticks += delta
            elapsed += seconds
            peaks.append(100 * delta / (CLK_TCK * seconds))
        result[process] = {
            "rss_peak_kb": max(rss, default=None), "rss_samples": len(rss),
            "cpu_intervals": len(peaks), "cpu_span_s": round(elapsed, 3),
            "cpu_single_core_pct_mean": round(100 * ticks / (CLK_TCK * elapsed), 3) if elapsed else None,
            "cpu_single_core_pct_peak": round(max(peaks), 3) if peaks else None,
        }
    return result


def resources(path, start, end):
    if not path.is_file():
        return {"missing": ["resources.csv"]}
    rows, missing, gaps = [], [], []
    with path.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream, strict=True)
        for raw in reader:
            row = {}
            for key in FIELDS:
                value = (raw.get(key) or "").strip()
                row[key] = (float(value) if key == "uptime_s" else int(value)) if value else None
            absent = [key for key, value in row.items() if value is None]
            if absent:
                missing.append({"line": reader.line_num, "uptime_s": row["uptime_s"], "fields": absent})
            if row["uptime_s"] is None:
                continue
            if not math.isfinite(row["uptime_s"]) or any(value < 0 for value in row.values() if value is not None):
                raise ValueError(f"invalid resource sample at line {reader.line_num}")
            if rows:
                previous = rows[-1]
                gap = row["uptime_s"] - previous["uptime_s"]
                if gap <= 0:
                    raise ValueError(f"nonmonotonic uptime at line {reader.line_num}")
                if gap > 1.5:
                    gaps.append([previous["uptime_s"], row["uptime_s"]])
                for key in FIELDS:
                    if key.endswith(("utime", "stime")) and None not in (row[key], previous[key]) and row[key] < previous[key]:
                        raise ValueError(f"{key} regressed at line {reader.line_num}")
            rows.append(row)
    if not rows:
        missing.append("no timed resource samples")
    window = [row for row in rows if start <= row["uptime_s"] < end]
    if not window:
        missing.append("no samples in detection window")
    elif window[0]["uptime_s"] - start > 1.5 or end - window[-1]["uptime_s"] > 1.5:
        missing.append("detection window edge more than 1.5s from nearest sample")
    return {"missing": missing, "gaps_over_1_5s": gaps, "all": resource_stats(rows),
            "detection_window": resource_stats(window)}


def report(directory):
    summary = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
    times = {stage: [] for stage in (*STAGES, "total")}
    frames = skipped = person_frames = multi_person_frames = 0
    first = previous = None
    with (directory / "detections.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            seq = row["seq"]
            if previous is None:
                first = seq
            elif seq <= previous:
                raise ValueError(f"nonmonotonic sequence {seq}")
            else:
                skipped += seq - previous - 1
            previous = seq
            frames += 1
            count = len(row["persons"])
            person_frames += count > 0
            multi_person_frames += count > 1
            values = [row["timing_ms"][stage] for stage in STAGES]
            if any(not math.isfinite(value) or value < 0 for value in values):
                raise ValueError(f"invalid timing at sequence {seq}")
            for stage, value in zip(STAGES, values):
                times[stage].append(value)
            times["total"].append(sum(values))
    seconds = summary["elapsed_seconds"]
    if not frames or not math.isfinite(seconds) or seconds <= 0:
        raise ValueError("no frames or invalid duration")
    start = summary["window_start_ns"] / 1e9
    counts = {"frames": frames, "skipped_sequences": skipped, "person_frames": person_frames}
    return {
        "directory": str(directory), "status": summary["status"], "elapsed_seconds": seconds,
        "first_seq": first, "last_seq": previous, **counts, "multi_person_frames": multi_person_frames,
        "fps": round(frames / seconds, 6),
        "summary_disagreements": [key for key, value in counts.items() if summary.get(key) != value],
        "timing_ms": {stage: percentiles(values) for stage, values in times.items()},
        "resources": resources(directory / "resources.csv", start, start + seconds),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", nargs="+", type=Path)
    args = parser.parse_args()
    runs = []
    failed = False
    for directory in args.directories:
        try:
            run = report(directory)
            failed |= run["status"] != "complete" or bool(run["summary_disagreements"])
        except (OSError, ValueError, KeyError, TypeError, csv.Error) as error:
            run = {"directory": str(directory), "error": str(error)}
            failed = True
        runs.append(run)
    print(json.dumps({"clk_tck": CLK_TCK, "quantile": "nearest rank", "runs": runs}, indent=2, allow_nan=False))
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
