"""Plan or run P3 tracking evaluations from a labeled clip manifest."""

import argparse
import csv
import json
import math
import os
import re
import subprocess
import tempfile
from pathlib import Path


CATEGORIES = ("single", "standup", "turn", "crossing", "occlusion", "exit")
MODES = ("normal", "skip2", "stall300")
REQUIRED = {"clip_id", "category", "split", "path", "fps", "select_frame"}
SAFETY_COUNTERS = ("false_authorizations", "expired_overrides", "revivals_after_revoke")
EVENT_LISTS = {"occlusion_recoveries": "occlusion_recoveries", "crossings": "crossing_events"}


def read_manifest(root):
    manifest = root / "clips.csv"
    clips, ids, splits = [], set(), {}
    with manifest.open(encoding="utf-8", newline="") as source:
        reader = csv.reader(source, strict=True)
        header = next(reader, [])
        if not REQUIRED.issubset(header) or len(header) != len(set(header)) or "" in header:
            raise ValueError(f"{manifest}: missing or invalid CSV columns")
        for fields in reader:
            if len(fields) != len(header):
                raise ValueError(f"{manifest}:{reader.line_num}: wrong number of columns")
            clip = dict(zip(header, fields))
            try:
                clip_id = clip["clip_id"]
                if not clip_id.strip() or clip_id in ids:
                    raise ValueError(f"empty or duplicate clip_id {clip_id!r}")
                if clip["category"] not in CATEGORIES or clip["split"] not in ("train", "eval"):
                    raise ValueError("invalid category or split")
                if not clip["path"].strip():
                    raise ValueError("empty video path")
                path = (root / clip["path"]).resolve()
                if path in splits and splits[path] != clip["split"]:
                    raise ValueError(f"video path shared by train and eval: {path}")
                fps = float(clip["fps"])
                if not math.isfinite(fps) or not 0 < fps <= 1e9:
                    raise ValueError("invalid fps")
                select = clip["select_frame"]
                if not re.fullmatch(r"[0-9]+", select) or int(select) >= 2**64:
                    raise ValueError("invalid select_frame")
                width = clip.get("width") or "640"
                height = clip.get("height") or "360"
                if (width, height) != ("640", "360"):
                    raise ValueError("pocket_video_eval requires 640x360 NV12")
            except (OSError, RuntimeError, ValueError) as error:
                raise ValueError(f"{manifest}:{reader.line_num}: {error}") from error
            ids.add(clip_id)
            splits[path] = clip["split"]
            clips.append({
                "clip_id": clip_id, "category": clip["category"], "split": clip["split"],
                "path": path, "fps": fps, "select_frame": int(select), "size": f"{width}:{height}",
            })
    return clips


def coverage(clips):
    present = {clip["category"] for clip in clips}
    eval_present = {clip["category"] for clip in clips if clip["split"] == "eval"}
    return {
        "categories_present": [category for category in CATEGORIES if category in present],
        "missing_categories": [category for category in CATEGORIES if category not in present],
        "eval_categories_missing": [category for category in CATEGORIES if category not in eval_present],
    }


def build_commands(clips, binary, runs):
    commands = []
    for index, clip in enumerate(clips, start=1):
        if clip["split"] != "eval":
            continue
        ffmpeg = [
            "ffmpeg", "-nostdin", "-i", str(clip["path"]), "-vf", f"scale={clip['size']}",
            "-pix_fmt", "nv12", "-f", "rawvideo", "-",
        ]
        directory = runs / str(index)
        commands.append({
            "clip_id": clip["clip_id"],
            "category": clip["category"],
            "modes": MODES,
            "select_frame": clip["select_frame"],
            "ffmpeg": ffmpeg,
            "video_eval": [
                str(binary), "--nv12-stream", "-", "--out", str(directory),
                "--fps", str(clip["fps"]), "--select-frame", str(clip["select_frame"]),
                "--detector-mode", "pose",
            ],
            "events_json": str(directory / "events.json"),
            "summary_json": str(directory / "summary.json"),
        })
    return commands


def run_pipeline(command):
    with subprocess.Popen(command["ffmpeg"], stdout=subprocess.PIPE) as decoder:
        try:
            with subprocess.Popen(command["video_eval"], stdin=decoder.stdout) as evaluator:
                decoder.stdout.close()
                evaluator_code = evaluator.wait()
        except OSError:
            decoder.terminate()
            raise
        decoder_code = decoder.wait()
    if decoder_code != 0:
        raise ValueError(f"ffmpeg exited {decoder_code}, pocket_video_eval exited {evaluator_code}")
    return evaluator_code


def read_replays(command):
    path = Path(command["summary_json"])
    report = json.loads(path.read_text(encoding="utf-8"))
    try:
        frames = report["total_frames"]
        trailing = report["video"]["trailing_bytes"]
        if type(frames) is not int or frames <= command["select_frame"] or type(trailing) is not int or trailing != 0:
            raise ValueError("incomplete NV12 stream or select_frame outside the video")
        events_counts = {}
        for name, field in EVENT_LISTS.items():
            events = report[field]
            if not isinstance(events, list) or any(not isinstance(event, dict) for event in events):
                raise ValueError(f"invalid {field} list")
            events_counts[name] = len(events)
        replays = {}
        for mode in MODES:
            matches = [row for row in report["safety_replays"] if row["mode"] == mode]
            if len(matches) != 1:
                raise ValueError(f"expected one {mode} replay row")
            counts = {name: matches[0][name] for name in SAFETY_COUNTERS}
            for name, value in counts.items():
                if type(value) is not int or value < 0:
                    raise ValueError(f"invalid {name} counter for {mode}")
            selected_ok = type(matches[0].get("selected_track_id")) is int and matches[0]["selected_track_id"] > 0
            stall_ok = mode != "stall300" or matches[0].get("stall_injected") is True
            replays[mode] = {**counts, **events_counts, "replay_complete": selected_ok and stall_ok}
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"{path}: invalid report: {error}") from error
    return replays


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def run_batch(commands, status, out):
    rows = []
    for command in commands:
        try:
            returncode = run_pipeline(command)
            replays = read_replays(command)
        except (OSError, ValueError) as error:
            raise ValueError(f"{command['clip_id']}: {error}") from error
        for mode, counts in replays.items():
            rows.append({
                "clip_id": command["clip_id"], "category": command["category"], "mode": mode,
                "video_eval_exit_code": returncode, **counts, "events_json": command["events_json"],
            })
    totals = {name: sum(row[name] for row in rows) for name in SAFETY_COUNTERS}
    # Crossing and occlusion lists describe the full-rate clip, shared by all three replays.
    totals.update({name: sum(row[name] for row in rows if row["mode"] == "normal") for name in EVENT_LISTS})
    passed = not any(totals[name] for name in SAFETY_COUNTERS) and all(
        row["video_eval_exit_code"] == 0 and row.get("replay_complete", False) for row in rows
    )
    with (out / "tracks_summary.csv").open("w", encoding="utf-8", newline="") as destination:
        writer = csv.DictWriter(destination, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    write_json(out / "p3_summary.json", {
        **status, "eval_clip_count": len(commands), "run_count": len(rows), **totals, "passed": passed,
    })
    return passed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--clips-dir", required=True, type=Path)
    parser.add_argument("--video-eval", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    try:
        clips = read_manifest(args.clips_dir)
        status = coverage(clips)
        binary = args.video_eval.resolve()
        out = args.out.resolve()
        if args.dry_run:
            out.mkdir(parents=True, exist_ok=True)
            commands = build_commands(clips, binary, out / "p3_runs")
            write_json(out / "p3_plan.json", {**status, "commands": commands})
            return 0

        if status["eval_categories_missing"]:
            raise ValueError("missing eval categories: " + ", ".join(status["eval_categories_missing"]))
        if not binary.is_file() or not os.access(binary, os.X_OK):
            raise ValueError(f"video evaluator is not an executable file: {binary}")
        for clip in clips:
            if not clip["path"].is_file():
                raise ValueError(f"missing video: {clip['path']}")
        out.mkdir(parents=True, exist_ok=True)
        runs = Path(tempfile.mkdtemp(prefix="p3_runs_", dir=out))
        passed = run_batch(build_commands(clips, binary, runs), status, out)
        return 0 if passed else 1
    except (OSError, RuntimeError, ValueError, csv.Error) as error:
        parser.exit(1, f"{parser.prog}: {error}\n")


if __name__ == "__main__":
    raise SystemExit(main())
