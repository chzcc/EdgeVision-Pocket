#!/usr/bin/env python3
"""Compare P1-C image translations and feedback in shared monotonic time windows."""

import argparse
import csv
import itertools
import json
import math
from pathlib import Path
from statistics import median


SECOND_NS = 1_000_000_000
HOLD_NS = 300_000_000
MIN_DIRECTION_PX = 0.5
ANGLES = ("cam_roll", "cam_pitch", "cam_yaw", "mtr_pitch", "mtr_roll", "mtr_yaw")
SERIAL_FIELDS = ("seq", "tx_ns", "rx_ns", "phase", "cycle", "pitch_cmd", *ANGLES)
MOTION_FIELDS = ("seq", "rx_ns", "dx", "dy", "quality", "valid")
DELTAS = (*[f"{angle}_deg" for angle in ANGLES], "dx_px", "dy_px")
PHASES = ("positive", "hold_pos", "negative", "hold_neg")
AXIS_FIELDS = (
    "cycle", "phase", "pitch_cmd", "status",
    "before_start_ns", "before_end_ns", "after_start_ns", "after_end_ns",
    "before_serial", "after_serial", "before_motion", "after_motion",
    *DELTAS, "image_axis", "image_sign",
)


def read_rows(path, fields, *, extra_fields=()):
    rows = []
    with path.open(encoding="utf-8", newline="") as source:
        reader = csv.DictReader(source)
        header = tuple(reader.fieldnames or ())
        if header not in (fields, fields + extra_fields):
            raise ValueError(f"{path.name}: unexpected CSV header")
        for row in reader:
            if None in row or any(value is None for value in row.values()):
                raise ValueError(f"{path.name}:{reader.line_num}: incomplete CSV row")
            row["rx_ns"] = int(row["rx_ns"])
            row["seq"] = int(row["seq"])
            if rows and (row["rx_ns"] <= rows[-1]["rx_ns"] or row["seq"] <= rows[-1]["seq"]):
                raise ValueError(f"{path.name}:{reader.line_num}: seq and rx_ns must increase")
            rows.append(row)
    return rows


def read_serial(path):
    rows = read_rows(path, SERIAL_FIELDS, extra_fields=("yaw_cmd",))
    previous_yaw = None
    unwrapped_yaw = 0.0
    for row in rows:
        row["cycle"] = int(row["cycle"])
        row["pitch_cmd"] = int(row["pitch_cmd"])
        if "yaw_cmd" in row:
            row["yaw_cmd"] = int(row["yaw_cmd"])
            if row["pitch_cmd"] != 0:
                raise ValueError("serial.csv: pitch_cmd must be zero in yaw mode")
        row["tx_ns"] = int(row["tx_ns"])
        if not 0 <= row["tx_ns"] <= row["rx_ns"]:
            raise ValueError("serial.csv: require 0 <= tx_ns <= rx_ns")
        phase, cycle = row["phase"], row["cycle"]
        if not ((phase in ("baseline", "final") and cycle == 0) or
                (phase in PHASES and 1 <= cycle <= 5)):
            raise ValueError("serial.csv: unknown phase or cycle")
        for angle in ANGLES:
            row[f"{angle}_deg"] = int(row[angle]) / 100
        yaw = row["cam_yaw_deg"]
        if previous_yaw is None:
            unwrapped_yaw = yaw
        else:
            unwrapped_yaw += (yaw - previous_yaw + 180) % 360 - 180
        row["cam_yaw_deg"] = unwrapped_yaw
        previous_yaw = yaw
    return rows


def read_motion(path):
    rows = read_rows(path, MOTION_FIELDS)
    for row in rows:
        if row["valid"] not in ("0", "1"):
            raise ValueError("motion.csv: valid must be 0 or 1")
        if row["valid"] == "1":
            row["dx_px"], row["dy_px"] = float(row["dx"]), float(row["dy"])
            if not all(math.isfinite(row[key]) for key in ("dx_px", "dy_px")):
                raise ValueError("motion.csv: non-finite translation")
    return rows


def window_stats(serial, motion, window, duration):
    if window is None:
        return {"start_ns": None, "end_ns": None, "serial": 0, "motion": 0, "values": {}}
    start, end = window
    feedback = [row for row in serial if start <= row["rx_ns"] <= end]
    images = [row for row in motion if start <= row["rx_ns"] <= end and row["valid"] == "1"]
    values = {}
    for samples, keys in ((feedback, DELTAS[:-2]), (images, DELTAS[-2:])):
        if len(samples) >= 2 and samples[-1]["rx_ns"] - samples[0]["rx_ns"] >= duration / 2:
            values.update({key: median(row[key] for row in samples) for key in keys})
    return {
        "start_ns": start, "end_ns": end, "serial": len(feedback), "motion": len(images),
        "values": values,
    }


def compare(before, after):
    return {
        key: round(after["values"][key] - before["values"][key], 6)
        if key in before["values"] and key in after["values"] else None
        for key in DELTAS
    }


def static_alignment(serial, motion):
    first, last = None, None
    if serial and motion:
        start = max(serial[0]["rx_ns"], motion[0]["rx_ns"] + SECOND_NS)
        end = min(serial[-1]["rx_ns"], motion[-1]["rx_ns"])
        if end - start > 2 * SECOND_NS:
            first, last = (start, start + SECOND_NS), (end - SECOND_NS, end)
    before = window_stats(serial, motion, first, SECOND_NS)
    after = window_stats(serial, motion, last, SECOND_NS)
    delta = compare(before, after)
    return {
        "mode": "static",
        "status": "OBSERVED" if all(value is not None for value in delta.values()) else "UNKNOWN",
        "first": before,
        "last": after,
        "delta": delta,
    }


def hold_window(rows):
    if not rows:
        return None
    end = rows[-1]["rx_ns"]
    return max(rows[0]["tx_ns"], end - HOLD_NS), end


def half_cycle(cycle, phase, command, before, after, command_field):
    row = {
        "cycle": cycle, "phase": phase, "pitch_cmd": 0, "status": "UNKNOWN",
        "before_start_ns": before["start_ns"], "before_end_ns": before["end_ns"],
        "after_start_ns": after["start_ns"], "after_end_ns": after["end_ns"],
        "before_serial": before["serial"], "after_serial": after["serial"],
        "before_motion": before["motion"], "after_motion": after["motion"],
        **compare(before, after),
        "image_axis": None, "image_sign": None,
    }
    row[command_field] = command
    return row


def classify_pair(positive, negative, command_field):
    if any(row[command_field] is None or any(row[key] is None for key in DELTAS)
           for row in (positive, negative)):
        return
    axes = DELTAS[-2:]
    axis = max(axes, key=lambda key: min(abs(positive[key]), abs(negative[key])))
    pos, neg = positive[axis], negative[axis]
    if min(abs(pos), abs(neg)) < MIN_DIRECTION_PX:
        return
    agrees = positive[command_field] > 0 > negative[command_field] and pos * neg < 0
    if command_field == "yaw_cmd":
        yaw_pos, yaw_neg = positive["mtr_yaw_deg"], negative["mtr_yaw_deg"]
        if not yaw_pos or not yaw_neg:
            return
        agrees = agrees and yaw_pos * yaw_neg < 0
    for row in (positive, negative):
        row["status"] = "OBSERVED" if agrees else "INCONSISTENT"
        row["image_axis"] = axis
        row["image_sign"] = 1 if row[axis] > 0 else -1


def point_alignment(serial, motion, command_field):
    groups = {}
    for key, rows in itertools.groupby(serial, key=lambda row: (row["cycle"], row["phase"])):
        if key in groups:
            raise ValueError("serial.csv: repeated non-contiguous phase")
        groups[key] = list(rows)
    result = []
    preceding = groups.get((0, "baseline"), [])
    for cycle in range(1, 6):
        positive, hold_pos, negative, hold_neg = (groups.get((cycle, phase), []) for phase in PHASES)
        stats = [
            window_stats(rows, motion, hold_window(rows), HOLD_NS)
            for rows in (preceding, hold_pos, hold_neg)
        ]
        halves = []
        for index, command_rows in enumerate((positive, negative)):
            command = median(row[command_field] for row in command_rows) if command_rows else None
            halves.append(half_cycle(cycle, PHASES[2 * index], command,
                                     *stats[index:index + 2], command_field))
        classify_pair(*halves, command_field)
        result.extend(halves)
        preceding = hold_neg
    counts = {status: sum(row["status"] == status for row in result)
              for status in ("OBSERVED", "UNKNOWN", "INCONSISTENT")}
    return result, {"mode": "yaw" if command_field == "yaw_cmd" else "point", "half_cycles": counts}


def analyze(run_dir):
    serial = read_serial(run_dir / "serial.csv")
    motion = read_motion(run_dir / "motion.csv")
    yaw_mode = bool(serial and "yaw_cmd" in serial[0])
    if not yaw_mode and all(row["phase"] == "baseline" for row in serial):
        rows = []
        summary = static_alignment(serial, motion)
    else:
        rows, summary = point_alignment(serial, motion, "yaw_cmd" if yaw_mode else "pitch_cmd")
    summary["clock"] = "CLOCK_MONOTONIC"
    summary["external_video"] = "UNVERIFIED"
    with (run_dir / "axis-map.csv").open("w", encoding="utf-8", newline="") as output:
        fields = (*AXIS_FIELDS, "yaw_cmd") if yaw_mode else AXIS_FIELDS
        writer = csv.DictWriter(output, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    with (run_dir / "alignment.json").open("w", encoding="utf-8") as output:
        json.dump(summary, output, indent=2, allow_nan=False)
        output.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    args = parser.parse_args()
    try:
        analyze(args.run_dir)
    except (OSError, ValueError, csv.Error) as error:
        parser.exit(1, f"join_axis: {error}\n")


if __name__ == "__main__":
    main()
