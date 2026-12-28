#!/usr/bin/env python3
"""Audit a P2 capture and optional detector runs using only the Python standard library."""

import argparse
from bisect import bisect_left
import csv
import json
from pathlib import Path


BRANCHES = ("detection", "preview")
SECOND_NS = 1_000_000_000
STREAM_TIMEOUT_NS = 2 * SECOND_NS


def read_csv(path):
    with path.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream, strict=True)
        if not reader.fieldnames:
            raise ValueError(f"{path}: missing header")
        for row in reader:
            if None in row or None in row.values():
                raise ValueError(f"{path}:{reader.line_num}: malformed row")
            yield {key: value if key in ("branch", "stage", "match", "sample") or
                   (key == "rc" and value == "void") else int(value)
                   for key, value in row.items()}


def stats_ms(values):
    ordered = sorted(values)
    n = len(ordered)
    if not n:
        return None
    return {
        **{f"p{p}": round(ordered[(p * n + 99) // 100 - 1] / 1e6, 6) for p in (50, 95, 99)},
        "max": round(ordered[-1] / 1e6, 6),
    }


def intervals(values):
    return [b - a for a, b in zip(values, values[1:])]


def source_clock(frames, field):
    raw = [frame[field] for frame in frames]
    steps = intervals(raw)
    clock = {"backsteps": sum(step < 0 for step in steps), "repeated": steps.count(0),
             "estimated_unit": None, "drift_ppm": None}
    if not steps or min(steps) <= 0:
        return clock
    span_ns = frames[-1]["rx_ns"] - frames[0]["rx_ns"]
    if span_ns <= 0:
        return clock
    raw_span = raw[-1] - raw[0]
    ratio = span_ns / raw_span
    clock["host_ns_per_tick"] = round(ratio, 9)
    # Estimate the scale from deltas only. Host scheduling jitter affects the endpoint drift.
    for unit, scale in (("ns", 1), ("us", 1000), ("ms", 1_000_000), ("s", SECOND_NS)):
        if abs(ratio / scale - 1) <= 0.05:
            clock["estimated_unit"] = unit
            clock["drift_ppm"] = round((raw_span * scale - span_ns) * 1e6 / span_ns, 3)
            break
    return clock


def audit_branch(name, frames, pool, errors):
    times = [frame["rx_ns"] for frame in frames]
    gaps = intervals(times)
    valid = sum(frame["valid"] == 1 for frame in frames)
    returned = sum(frame["release_rc"] == 0 for frame in frames)
    if not valid or any(frame["seq"] != i or frame["release_ns"] < frame["rx_ns"]
                        or frame["cache_rc"] for i, frame in enumerate(frames, 1)):
        errors.append(f"{name}: invalid sequence, receive/release order or cache status")
    if any(gap <= 0 for gap in gaps) or [f["interval_ns"] for f in frames] != ([0] + gaps if frames else []):
        errors.append(f"{name}: inconsistent receive intervals")
    steps = [(b["frame_id"] - a["frame_id"]) % (1 << 32) for a, b in zip(frames, frames[1:])]
    missing = sum(step - 1 for step in steps if 1 < step < 1 << 31)
    wraps = sum(b["frame_id"] < a["frame_id"] and step < 1 << 31
                for a, b, step in zip(frames, frames[1:], steps))
    expected = {
        "borrowed": len(frames), "returned": returned, "valid": valid, "invalid": len(frames) - valid,
        "missing": missing, "discontinuities": sum(step != 1 for step in steps), "wraps": wraps,
        "timestamp_backsteps": sum(b["timestamp_raw"] < a["timestamp_raw"] for a, b in zip(frames, frames[1:])),
        "interval_min_ns": min(gaps, default=0), "interval_max_ns": max(gaps, default=0),
        "outstanding": len(frames) - returned,
        "pending": pool["output_copies"] - pool["superseded"] - pool["consumed"],
    }
    mismatch = [key for key, value in expected.items() if pool[key] != value]
    if mismatch:
        errors.append(f"{name}: pool disagreement: {','.join(mismatch)}")
    if (returned != len(frames) or valid != len(frames) or pool["outstanding"]
            or pool["pending"] or pool["duplicate_returns"]
            or pool["max_held"] != int(bool(frames)) or pool["max_held"] > pool["capacity"]):
        errors.append(f"{name}: invalid frames or unbalanced ownership")
    if pool["output_copies"] + pool["busy_drops"] != valid:
        errors.append(f"{name}: missing output accounting")
    return {
        **{key: pool[key] for key in (
            "valid", "invalid", "get_errors", "missing", "discontinuities", "wraps", "borrowed",
            "returned", "max_held", "outstanding", "duplicate_returns", "pending", "busy_drops",
            "superseded", "consumed",
        )},
        "span_s": round((times[-1] - times[0]) / SECOND_NS, 6) if times else 0,
        "interval_ms": stats_ms(gaps),
        "hold_ms": stats_ms([f["release_ns"] - f["rx_ns"] for f in frames]),
        **{field: source_clock(frames, field) for field in ("timestamp_raw", "sys_timestamp_raw")},
    }


def audit_pairs(branches, errors):
    missing = dict.fromkeys(BRANCHES, 0)
    invalid = 0
    skew = []
    for name, peer_name in (BRANCHES, BRANCHES[::-1]):
        peers = branches[peer_name]
        for frame in branches[name]:
            seq = frame["peer_seq"]
            if seq == 0 and frame["match"] == "unmatched":
                missing[name] += 1
                continue
            other = peers[seq - 1] if 0 < seq <= len(peers) else None
            if (other is None or frame["match"] != "matched" or other["match"] != "matched"
                    or not frame["valid"] or not other["valid"] or other["peer_seq"] != frame["seq"]
                    or any(frame[key] != other[key] for key in ("frame_id", "timestamp_raw"))
                    or abs(frame["rx_ns"] - other["rx_ns"]) > SECOND_NS):
                invalid += 1
            elif name == "detection":
                skew.append(abs(frame["rx_ns"] - other["rx_ns"]))
    if invalid or not skew:
        errors.append("invalid peer records or no verified pairs")
    return {"pairs": len(skew), "unmatched": missing, "invalid_peer_records": invalid,
            "abs_rx_skew_ms": stats_ms(skew)}


def count_during(times, stall):
    return bisect_left(times, stall["end_ns"]) - bisect_left(times, stall["start_ns"])


def audit_detector(directory, capture, stalls, errors):
    with (directory / "detections.jsonl").open(encoding="utf-8") as stream:
        rows = [json.loads(line) for line in stream]
    times = [row["rx_ns"] for row in rows]
    gaps = intervals(times)
    seq_steps = intervals([row["seq"] for row in rows])
    mismatch = 0
    for row in rows:
        seq = row["seq"]
        if (not 0 < seq <= len(capture) or not capture[seq - 1]["valid"]
                or any(row[key] != capture[seq - 1][key] for key in ("rx_ns", "frame_id", "timestamp_raw"))):
            mismatch += 1
    if not rows or mismatch or any(step <= 0 for step in gaps + seq_steps):
        errors.append(f"{directory}: empty, nonmonotonic or mismatched detection records")
    summary_path = directory / "summary.json"
    summary = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.is_file() else {}
    start = summary.get("window_start_ns") or (times[0] if times else None)
    seconds = summary.get("requested_seconds")
    end = start + round(seconds * SECOND_NS) if start is not None and seconds else (times[-1] if times else None)
    if summary and (summary.get("status") != "complete" or summary.get("frames") != len(rows)
                    or not times or times[0] != start or times[-1] >= end):
        errors.append(f"{directory}: incomplete or inconsistent summary")
    during = [count_during(times, stall) if start is not None and start <= stall["start_ns"]
              and stall["end_ns"] <= end else None for stall in stalls]
    if 0 in during:
        errors.append(f"{directory}: no detected frames during a covered stall")
    if max(gaps, default=0) >= STREAM_TIMEOUT_NS or (times and end - times[-1] >= STREAM_TIMEOUT_NS):
        errors.append(f"{directory}: detection gap reached the 2s stream timeout")
    return {
        "directory": str(directory), "frames": len(rows), "mismatched": mismatch,
        "skipped_sequences": sum(max(0, step - 1) for step in seq_steps),
        "interval_ms": stats_ms(gaps), "window_start_ns": start, "window_end_ns": end,
        "summary_status": summary.get("status"), "fps": round(len(rows) / seconds, 3) if seconds else None,
        "frames_during_stalls": during,
    }


def audit(directory, detector_dirs):
    errors = []
    branches = {name: [] for name in BRANCHES}
    for frame in read_csv(directory / "frames.csv"):
        branches[frame["branch"]].append(frame)
    pools = list(read_csv(directory / "pool.csv"))
    if sorted(row["branch"] for row in pools) != sorted(BRANCHES):
        raise ValueError("expected one pool row per branch")
    metrics = {pool["branch"]: audit_branch(pool["branch"], branches[pool["branch"]], pool, errors)
               for pool in pools}
    pairs = audit_pairs(branches, errors)
    lifecycle = list(read_csv(directory / "lifecycle.csv"))
    failures = {event["stage"]: event["rc"] for event in lifecycle if event["rc"] not in (0, "void")}
    void_calls = [event["stage"] for event in lifecycle if event["rc"] == "void"]
    stages = [event["stage"] for event in lifecycle]
    pause = ("flow_pause", "flow_stop_begin") if {"flow_pause", "flow_stop_begin"}.intersection(stages) else ()
    unbind = (("unbind_isp_vse", "unbind_vin_isp", "detach_camera")
              if {"unbind_isp_vse", "unbind_vin_isp", "detach_camera"}.intersection(stages) else ())
    soft = "input_alloc" in stages
    vse = ("vse_stop", "vse_close") if soft else ("vse_close", "isp_close")
    free = ("input_free",) if soft else ()
    required = ("flow_start", "preview_start", *pause, "flow_stop", *unbind, *vse, "vin_close",
                "camera_close", "flow_close", *free, "memory_close", "exit")
    if soft:
        raw = list(read_csv(directory / "vin.csv"))
        if not raw or any(len(raw) != len(branches[name]) for name in BRANCHES):
            errors.append("missing VIN or VSE frames")
        for seq, row in enumerate(raw, 1):
            if (any(row[k] != seq for k in ("seq", "detection_seq", "preview_seq"))
                    or row["completed"] != 1
                    or any(row[k] for k in ("cache_rc", "convert_rc", "release_rc", "flush_rc", "send_rc"))):
                errors.append(f"VIN {seq}: incomplete transfer")
                break
    if (failures or any(stage not in ("vse_close", "isp_close", "vin_close", "flow_close") for stage in void_calls)
            or stages[-len(required):] != list(required)
            or any(gap < 0 for gap in intervals([event["mono_ns"] for event in lifecycle]))):
        errors.append("failed, incomplete or out-of-order lifecycle")
    stalls = list(read_csv(directory / "preview-stalls.csv"))
    times = {name: [frame["rx_ns"] for frame in frames] for name, frames in branches.items()}
    preview = branches["preview"]
    durations = []
    previous_end = 0
    for index, stall in enumerate(stalls, 1):
        seq = stall["seq"]
        duration = stall["end_ns"] - stall["start_ns"]
        durations.append(duration)
        if (stall["stall"] != index or stall["start_ns"] < previous_end or stall["requested_ms"] != 300
                or duration < 300_000_000 or not 0 < seq <= len(preview)
                or preview[seq - 1]["frame_id"] != stall["frame_id"]
                or preview[seq - 1]["rx_ns"] > stall["start_ns"]):
            errors.append(f"stall {index}: invalid timing or preview identity")
        previous_end = stall["end_ns"]
    if len(stalls) not in (0, 10):
        errors.append("expected zero or ten preview stalls")
    during = {name: [count_during(values, stall) for stall in stalls] for name, values in times.items()}
    if 0 in during["detection"]:
        errors.append("no detection-branch capture during a preview stall")
    detectors = [audit_detector(path, branches["detection"], stalls, errors) for path in detector_dirs]
    return {
        "ok": not errors, "errors": errors, "directory": str(directory), "branches": metrics,
        "clock": "CLOCK_MONOTONIC ns; raw units inferred within 5%; drift ppm = (scaled raw span / rx span - 1) * 1e6",
        "pairing": pairs, "lifecycle": {"events": len(stages), "failures": failures, "void_calls": void_calls,
                                       "exit_rc": lifecycle[-1]["rc"] if stages and stages[-1] == "exit" else None},
        "preview_stalls": {"count": len(stalls), "duration_ms": [round(value / 1e6, 6) for value in durations],
                           "capture_frames_during": during},
        "detectors": detectors,
        "stall_basis": "rx_ns in [start_ns,end_ns); null for detector windows without full coverage",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, help="directory containing source.c CSV logs")
    parser.add_argument("detectors", nargs="*", type=Path, help="directories containing detections.jsonl")
    args = parser.parse_args()
    try:
        report = audit(args.capture, args.detectors)
        print(json.dumps(report, separators=(",", ":"), allow_nan=False))
    except (OSError, ValueError, KeyError, TypeError, csv.Error) as error:
        print(json.dumps({"ok": False, "errors": [str(error)]}))
        return 2
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
