#!/usr/bin/env python3
"""Independently verify the P2 start/stop batch against its raw CSVs and lifecycle.tsv."""

import argparse
import csv
import json
from pathlib import Path


BRANCHES = ("detection", "preview")
ROUNDS = tuple(f"round-{i:02}" for i in range(1, 11))
CASES = {"fail-vin": 1, "sigterm": 143, **dict.fromkeys(ROUNDS, 0)}
COUNTERS = ("valid", "invalid", "borrowed", "returned", "outstanding", "duplicate_returns",
            "pending", "release_errors", "get_errors")
VOID_CLOSES = ("vse_close", "isp_close", "vin_close", "flow_close")
VIN_FIELDS = ("seq", "frame_id", "timestamp_raw", "sys_timestamp_raw", "rx_ns", "release_ns",
              "buffer_index", "width", "height", "stride", "vstride", "format", "planes", "size",
              "cache_rc", "convert_rc", "release_rc", "flush_rc", "send_rc", "send_ns",
              "detection_seq", "preview_seq", "completed")
VIN_COUNTERS = ("borrowed", "returned", "outstanding", "duplicate_returns", "release_errors",
                "completed", "pending")


def read(path, delimiter=",", fields=()):
    with path.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream, delimiter=delimiter, strict=True)
        if not reader.fieldnames or len(set(reader.fieldnames)) != len(reader.fieldnames):
            raise ValueError(f"{path}: missing or duplicate header")
        if not set(fields).issubset(reader.fieldnames):
            raise ValueError(f"{path}: missing fields")
        for row in reader:
            if None in row or None in row.values():
                raise ValueError(f"{path}:{reader.line_num}: malformed row")
            yield row


def check_events(directory, case, soft, errors):
    events = list(read(directory / "lifecycle.csv"))
    times = [int(row["mono_ns"]) for row in events]
    stages = [row["stage"] for row in events]
    soft_stages = {"input_alloc", "input_layout", "vse_start", "vse_stop", "input_free"}
    if soft_stages.intersection(stages) and not soft:
        errors.append("software ISP lifecycle without vin.csv")
    required = ["memory_open", "camera_open", "vin_init"]
    if case == "fail-vin":
        required += ["injected_after_vin", "vin_close", "camera_close", "memory_close", "exit"]
        if soft_stages.intersection(stages):
            errors.append("software ISP started after VIN injection")
    elif soft:
        required += ["input_alloc", "input_layout", "vse_open", "vse_attr", "vse_input",
                     "vse_output_0", "vse_pool_0", "vse_output_1", "vse_pool_1", "flow_open",
                     "flow_add_vin", "vse_start", "attach_camera", "flow_start", "preview_start",
                     "flow_pause", "flow_stop_begin", "flow_stop", "detach_camera", "vse_stop", "vse_close",
                     "vin_close", "camera_close", "flow_close", "input_free", "memory_close", "exit"]
        if any(stage in stages for stage in ("isp_init", "isp_close", "flow_add_isp", "vin_to_isp", "isp_to_vse")):
            errors.append("hardware ISP events in software ISP lifecycle")
    else:
        pause = ["flow_pause", "flow_stop_begin"] if {"flow_pause", "flow_stop_begin"}.intersection(stages) else []
        required += ["isp_init", "vse_open", "flow_open", "vin_to_isp", "isp_to_vse", "attach_camera",
                     "flow_start", "preview_start", *pause, "flow_stop", "unbind_isp_vse",
                     "unbind_vin_isp", "detach_camera",
                     "vse_close", "isp_close", "vin_close", "camera_close", "flow_close", "memory_close", "exit"]
    if ([stage for stage in stages if stage in required] != required or stages[-1:] != ["exit"]
            or any(b < a for a, b in zip(times, times[1:]))
            or (case == "fail-vin" and any(stage in stages for stage in ("isp_init", "flow_start", "flow_stop")))
            or (case != "fail-vin" and "injected_after_vin" in stages)):
        errors.append("missing, repeated or out-of-order lifecycle events")
    for row in events:
        stage = row["stage"]
        expected = {"exit": str(CASES[case]), "injected_after_vin": "-1"}.get(stage, "0")
        if stage in VOID_CLOSES:
            expected = "void"
        if row["rc"] != expected:
            errors.append(f"{stage} rc={row['rc']} expected {expected}")
    timestamps = dict(zip(stages, times))
    return next((row["rc"] for row in events if row["stage"] == "exit"), None), timestamps


def check_branch(name, records, pool, timestamps, empty, errors):
    valid = sum(row["valid"] == "1" for row in records)
    returned = sum(row["release_rc"] == "0" for row in records)
    pending = int(pool["output_copies"]) - int(pool["superseded"]) - int(pool["consumed"])
    values = {
        "valid": valid, "invalid": len(records) - valid, "borrowed": len(records), "returned": returned,
        "outstanding": len(records) - returned, "duplicate_returns": int(pool["duplicate_returns"]),
        "pending": pending, "release_errors": len(records) - returned, "get_errors": int(pool["get_errors"]),
    }
    mismatch = [key for key in COUNTERS if key != "release_errors" and int(pool[key]) != values[key]]
    if mismatch:
        errors.append(f"{name}: pool mismatch {','.join(mismatch)}")
    if bool(valid) == empty:
        errors.append(f"{name}: {'unexpected frames' if empty else 'no valid frames'}")
    if any(values[key] for key in ("invalid", "outstanding", "pending", "duplicate_returns", "release_errors")):
        errors.append(f"{name}: invalid frames or unbalanced ownership")
    if (int(pool["max_held"]) != int(bool(records)) or int(pool["output_copies"]) + int(pool["busy_drops"]) != valid
            or any(int(row["seq"]) != i or int(row["cache_rc"]) != 0 for i, row in enumerate(records, 1))):
        errors.append(f"{name}: inconsistent sequence, cache or output accounting")
    stop = timestamps.get("flow_stop")
    last = None
    for row in records:
        rx, release = int(row["rx_ns"]), int(row["release_ns"])
        if not timestamps.get("flow_start", 0) <= rx <= release <= (stop or 0) or (last and rx < last):
            errors.append(f"{name}: invalid receive/release time")
            break
        if row["valid"] == "1" and row["release_rc"] == "0":
            last = release
    values["first_frame_ms"] = (round((int(records[0]["rx_ns"]) - timestamps["flow_start"]) / 1e6, 6)
                                if records and "flow_start" in timestamps else None)
    values["last_release_to_flow_stop_ms"] = round((stop - last) / 1e6, 6) if last and stop else None
    return values


def check_vin(directory, frames, times, empty, errors):
    records = [{key: int(row[key]) for key in VIN_FIELDS}
               for row in read(directory / "vin.csv", fields=VIN_FIELDS)]
    borrowed = len(records)
    returned = completed = duplicates = 0
    seen_seq, seen_frames = set(), set()
    last_release = previous_end = 0
    stop = times.get("flow_stop")
    for index, row in enumerate(records, 1):
        seq = row["seq"]
        identity = (row["frame_id"], row["timestamp_raw"], row["buffer_index"])
        duplicate = seq in seen_seq or identity in seen_frames
        seen_seq.add(seq)
        seen_frames.add(identity)
        if row["release_rc"] == 0:
            returned += 1
            duplicates += duplicate
            last_release = row["release_ns"]
        if row["completed"] == 1:
            completed += 1
        if (seq != index or duplicate or row["completed"] != 1
                or any(row[key] for key in ("cache_rc", "convert_rc", "release_rc", "flush_rc", "send_rc"))):
            errors.append(f"vin row {index}: duplicate, incomplete or failed transaction")
        if not max(previous_end, times.get("flow_start", 0)) <= row["rx_ns"] <= row["release_ns"] <= row["send_ns"] <= (stop or 0):
            errors.append(f"vin row {index}: invalid receive/release/send order")
        for branch in BRANCHES:
            output_seq = row[f"{branch}_seq"]
            if output_seq != index or output_seq > len(frames[branch]):
                errors.append(f"vin row {index}: missing or repeated {branch} output")
                continue
            output = frames[branch][output_seq - 1]
            if int(output["rx_ns"]) < row["send_ns"]:
                errors.append(f"vin row {index}: {branch} received before send")
            previous_end = max(previous_end, int(output["release_ns"]))
    if bool(borrowed) == empty or any(len(frames[branch]) != borrowed for branch in BRANCHES):
        errors.append("VIN frame count inconsistent with case or output branches")
    return {
        "borrowed": borrowed, "returned": returned, "outstanding": borrowed - returned,
        "duplicate_returns": duplicates, "release_errors": borrowed - returned,
        "completed": completed, "pending": borrowed - completed,
        "last_release_to_flow_stop_ms": round((stop - last_release) / 1e6, 6) if stop and last_release else None,
    }


def check_case(root, name, recorded, soft):
    directory = root / name
    errors = []
    exit_rc, times = check_events(directory, name, soft, errors)
    pools = list(read(directory / "pool.csv"))
    if sorted(pool["branch"] for pool in pools) != sorted(BRANCHES):
        raise ValueError("expected one pool row per branch")
    frames = {branch: [] for branch in BRANCHES}
    for row in read(directory / "frames.csv"):
        frames[row["branch"]].append(row)
    branches = {
        pool["branch"]: check_branch(pool["branch"], frames[pool["branch"]], pool, times,
                                     name == "fail-vin", errors)
        for pool in pools
    }
    if soft:
        branches["vin"] = check_vin(directory, frames, times, name == "fail-vin", errors)
    result = "FAIL" if errors else "PASS"
    if (recorded["expected_rc"] != str(CASES[name]) or recorded["actual_rc"] != exit_rc
            or recorded["result"] != result or (result == "PASS" and recorded["detail"] != "-")):
        errors.append("lifecycle.tsv disagrees with raw logs")
    return {"ok": not errors, "exit_rc": exit_rc, "errors": errors, "branches": branches}


def audit(root):
    rows = list(read(root / "lifecycle.tsv", "\t"))
    table = {row["case"]: row for row in rows}
    errors = []
    if len(rows) != len(table) or set(table) != {*CASES, "summary"}:
        errors.append("missing, duplicate or unexpected lifecycle.tsv entries")
    if {path.name for path in root.glob("round-*") if path.is_dir()} != set(ROUNDS):
        errors.append("expected exactly ten round directories")
    runs = {}
    soft = any((root / name / "vin.csv").is_file() for name in CASES)
    for name in CASES:
        try:
            runs[name] = check_case(root, name, table.get(name, {}), soft)
        except (OSError, KeyError, ValueError, csv.Error) as error:
            runs[name] = {"ok": False, "errors": [str(error)]}
    passed = sum(run["ok"] for run in runs.values())
    failed = len(CASES) - passed
    summary = table.get("summary", {})
    if (summary.get("expected_rc") != "0" or summary.get("actual_rc") != str(int(bool(failed)))
            or summary.get("result") != ("FAIL" if failed else "PASS")
            or summary.get("detail") != f"passed={passed} failed={failed} skipped=0"):
        errors.append("lifecycle.tsv summary disagrees with audit")
    completed = [runs[name]["branches"] for name in ROUNDS if "branches" in runs[name]]
    totals = {branch: {key: sum(run[branch][key] for run in completed) for key in COUNTERS}
              for branch in BRANCHES}
    if soft:
        totals["vin"] = {key: sum(run["vin"][key] for run in completed) for key in VIN_COUNTERS}
    return {"ok": not errors and not failed, "errors": errors, "passed": passed, "failed": failed,
            "rounds_counted": len(completed), "rounds_passed": sum(runs[name]["ok"] for name in ROUNDS),
            "round_totals": totals, "runs": runs}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path)
    args = parser.parse_args()
    try:
        result = audit(args.batch)
    except (OSError, KeyError, ValueError, csv.Error) as error:
        result = {"ok": False, "errors": [str(error)]}
    print(json.dumps(result, separators=(",", ":")))
    return int(not result["ok"])


if __name__ == "__main__":
    raise SystemExit(main())
