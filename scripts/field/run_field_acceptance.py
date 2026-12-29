"""Score the Track B field summaries without opening devices or running capture tools."""

import argparse
import json
import math
import os
import stat
from pathlib import Path


def count(minimum, maximum=None):
    label = f"integer >= {minimum}" if maximum is None else f"integer in [{minimum}, {maximum}]"
    return label, lambda value: type(value) is int and value >= minimum and (maximum is None or value <= maximum)


def rate(minimum, upper_inclusive=True):
    bracket = "]" if upper_inclusive else ")"
    return (
        f"number in [{minimum}, 1{bracket}",
        lambda value: type(value) in (int, float) and
        (minimum <= value <= 1 if upper_inclusive else minimum <= value < 1),
    )


def exact(expected):
    return json.dumps(expected), lambda value: type(value) is type(expected) and value == expected


def focus_distances(value):
    return (type(value) is list and all(type(item) in (int, float) for item in value)
            and value == [0.5, 1, 2, 3])


TRACKS = (
    ("B2/P7-A", "Capture sharp and blurred focus targets at 0.5, 1, 2 and 3 m.", "p7a_focus", {
        "distances_covered": ("ordered distances [0.5, 1, 2, 3] in metres", focus_distances),
        "sample_requirement_met": exact(True),
        "balanced_accuracy": rate(0.85),
    }),
    ("B3/P3", "Evaluate real Pose video across all six categories and three replay cadences.", "p3_eval", {
        "detector_mode": exact("pose"),
        "annotated_clip_count": count(18),
        "eval_clip_count": count(6),
        "eval_categories_missing": exact([]),
        "run_count": count(18),
        "false_authorizations": count(0, 0),
        "expired_overrides": count(0, 0),
        "revivals_after_revoke": count(0, 0),
        "pose_anchor_metrics_verified": exact(True),
        "passed": exact(True),
    }),
    ("B4/P4", "Record authorized step trials by direction and framing A/B with the selected subject.", "p4_servo", {
        "authorized_step": exact(True),
        "step_trials": count(20, 20),
        "step_passed_trials": count(18, 20),
        "min_direction_passes": count(4, 5),
        "limit_hits": count(0, 0),
        "unauthorized_outputs": count(0, 0),
        "bbox_composition_rate": rate(0),
        "min_eye_line_trial_rate": rate(0.85),
        "wrong_subject_switches": count(0, 0),
        "auto_restarts_after_revoke": count(0, 0),
    }),
    ("B5/P5", "Run stop-and-capture trials using measured angular-rate feedback.", "p5_snapshot", {
        "angular_rate_feedback_verified": exact(True),
        "trials": count(20, 20),
        "successful_snapshots": count(18, 20),
        "wrong_frames": count(0, 0),
        "duplicates": count(0, 0),
        "false_successes": count(0, 0),
    }),
    ("B6/P6", "Measure handheld yaw, pitch and roll stabilization and verify the end-to-end sample.", "p6_handheld", {
        "yaw_residual_ratio": rate(0, upper_inclusive=False),
        "pitch_residual_ratio": rate(0, upper_inclusive=False),
        "roll_residual_ratio": rate(0, upper_inclusive=False),
        "min_composition_rate": rate(0.80),
        "wrong_subject_switches": count(0, 0),
        "end_to_end_sample_verified": exact(True),
    }),
)


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key {key!r}")
        result[key] = value
    return result


def finite_number(text):
    value = float(text)
    if not math.isfinite(value):
        raise ValueError("non-finite JSON number")
    return value


def score_track(artifacts, track, dry_run):
    identifier, checklist, directory, fields = track
    summary = f"{directory}/summary.json"
    entry = {
        "id": identifier, "checklist": checklist, "summary": summary,
        "requirements": {key: label for key, (label, _) in fields.items()},
        "status": "PENDING_HARDWARE", "metrics": {}, "issues": [],
    }
    if dry_run:
        return entry

    parts = Path(summary).parts
    if any(part in ("..", "") for part in parts):
        entry.update(status="FAIL", issues=["invalid summary path"])
        return entry
    current = artifacts
    for idx, part in enumerate(parts):
        current = current / part
        try:
            info = os.lstat(current)
        except FileNotFoundError:
            entry["issues"].append("summary file missing")
            return entry
        except OSError as error:
            entry.update(status="FAIL", issues=[f"invalid summary: {error}"])
            return entry
        if stat.S_ISLNK(info.st_mode):
            entry.update(status="FAIL", issues=["symlinked evidence path rejected"])
            return entry
        if idx < len(parts) - 1:
            if not stat.S_ISDIR(info.st_mode):
                entry.update(status="FAIL", issues=["summary parent is not a directory"])
                return entry
        elif not stat.S_ISREG(info.st_mode):
            entry.update(status="FAIL", issues=["summary path is not a regular file"])
            return entry

    path = current
    try:
        with path.open(encoding="utf-8") as source:
            data = json.load(source, object_pairs_hook=unique_object,
                             parse_float=finite_number, parse_constant=finite_number)
        if type(data) is not dict:
            raise ValueError("expected a JSON object")
    except (OSError, ValueError, RecursionError) as error:
        entry.update(status="FAIL", issues=[f"invalid summary: {error}"])
        return entry

    for key, (label, check) in fields.items():
        if key not in data:
            entry["issues"].append(f"missing field {key}")
        elif not check(data[key]):
            entry["issues"].append(f"{key} must be {label}")
        else:
            entry["metrics"][key] = data[key]
    if not entry["issues"]:
        if identifier == "B3/P3" and data["run_count"] != 3 * data["eval_clip_count"]:
            entry["issues"].append("run_count must equal 3 * eval_clip_count")
        if identifier == "B3/P3" and data["eval_clip_count"] > data["annotated_clip_count"]:
            entry["issues"].append("eval_clip_count exceeds annotated_clip_count")
        if identifier == "B4/P4":
            minimum = data["min_direction_passes"]
            if not 4 * minimum <= data["step_passed_trials"] <= minimum + 15:
                entry["issues"].append("step_passed_trials is inconsistent with min_direction_passes")
    entry["status"] = "FAIL" if entry["issues"] else "PASS"
    return entry


def markdown(report):
    lines = ["# Track B field acceptance", "", f"Overall status **{report['status']}**", ""]
    if report["dry_run"]:
        lines.extend(["Run the X5 checklist in this order after power-on and explicit motion authorization.",
                      "Use one JSON object per summary. The fields below are required.", ""])
    for entry in report["tracks"]:
        lines.extend([f"## {entry['id']} - {entry['status']}", "",
                      entry["checklist"], "", f"Summary **{entry['summary']}**", ""])
        if report["dry_run"]:
            lines.extend(f"- **{key}** {label}" for key, label in entry["requirements"].items())
        else:
            lines.extend(f"- **{key}** = {json.dumps(value)}" for key, value in entry["metrics"].items())
            lines.extend(f"- {issue}" for issue in entry["issues"])
        lines.append("")
    if report["dry_run"]:
        lines.extend(["- B3 runs must equal three times the eval clip count, which cannot exceed the annotated count.",
                      "- B4's step total must agree with the minimum of four five-trial directions.",
                      "- B6 ratios divide camera residual RMS by base input RMS in the same window and band.", ""])
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--artifacts-dir", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    tracks = [score_track(args.artifacts_dir, track, args.dry_run) for track in TRACKS]
    statuses = {track["status"] for track in tracks}
    status = "FAIL" if "FAIL" in statuses else "PENDING_HARDWARE" if "PENDING_HARDWARE" in statuses else "PASS"
    report = {"dry_run": args.dry_run, "status": status, "tracks": tracks}
    rendered = markdown(report)
    try:
        args.out.mkdir(parents=True, exist_ok=True)
        (args.out / "ACCEPTANCE_SCORECARD.json").write_text(
            json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        (args.out / "ACCEPTANCE_SCORECARD.md").write_text(rendered, encoding="utf-8")
    except OSError as error:
        parser.exit(1, f"could not write scorecard: {error}\n")
    if args.dry_run:
        print(rendered, end="")
        return 0
    print(status)
    return {"PASS": 0, "FAIL": 1, "PENDING_HARDWARE": 2}[status]


if __name__ == "__main__":
    raise SystemExit(main())
