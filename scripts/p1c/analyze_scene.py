#!/usr/bin/env python3
"""Measure image translation relative to a fixed reference in a 320x180 Y8 run."""

import argparse
import csv
import json
from pathlib import Path

try:
    import numpy as np
except ImportError:
    np = None


WIDTH, HEIGHT = 320, 180
WARMUP_NS = 1_000_000_000
STABLE_REFERENCE_FRAMES = 3
MAX_WARMUP_SHIFT_PX = 1.5
MIN_QUALITY = 0.55


def read_manifest(path):
    with path.open(encoding="utf-8", newline="") as source:
        reader = csv.reader(source)
        if next(reader, None) != ["seq", "rx_ns", "frame_id"]:
            raise ValueError("scene.csv must have columns seq,rx_ns,frame_id")
        manifest = []
        for line, row in enumerate(reader, start=2):
            try:
                seq, rx_ns, frame_id = map(int, row)
            except ValueError as error:
                raise ValueError(f"scene.csv line {line}: expected three integers") from error
            if min(seq, rx_ns, frame_id) < 0:
                raise ValueError(f"scene.csv line {line}: negative metadata")
            if manifest and (seq <= manifest[-1][0] or rx_ns <= manifest[-1][1]):
                raise ValueError(f"scene.csv line {line}: seq and rx_ns must increase")
            manifest.append((seq, rx_ns))
    if not manifest:
        raise ValueError("scene.csv has no frames")
    return manifest


def spectrum(frame, window):
    if frame.std() < 5.0 or min(
        np.diff(frame, axis=0).std(), np.diff(frame, axis=1).std()
    ) < 2.0:
        return None
    return np.fft.rfft2((frame - frame.mean()) * window)


def overlap_quality(reference, frame, dx, dy):
    height, width = reference.shape
    left, right = max(0, -dx), min(width, width - dx)
    top, bottom = max(0, -dy), min(height, height - dy)
    a = reference[top:bottom, left:right]
    b = frame[top + dy:bottom + dy, left + dx:right + dx]
    a = a - a.mean()
    b = b - b.mean()
    std_product = a.std() * b.std()
    if std_product < 25.0:
        return 0.0
    return float(np.clip((a * b).mean() / std_product, 0.0, 1.0))


def peak_offset(before, peak, after):
    curvature = before - 2 * peak + after
    return 0.5 * (before - after) / curvature if curvature < 0 else 0.0


def match(reference, frame, reference_fft, frame_fft):
    product = frame_fft * reference_fft.conj()
    magnitude = np.abs(product)
    phase = product / np.maximum(magnitude, magnitude.max() * 1e-8)
    correlation = np.fft.irfft2(phase, s=reference.shape, axes=(0, 1))
    row, col = np.unravel_index(correlation.argmax(), correlation.shape)
    dx = int((col + WIDTH // 2) % WIDTH - WIDTH // 2)
    dy = int((row + HEIGHT // 2) % HEIGHT - HEIGHT // 2)
    if abs(dx) > WIDTH // 4 or abs(dy) > HEIGHT // 4:
        return None, None, 0.0

    peak = correlation[row, col]
    dx_sub = peak_offset(correlation[row, col - 1], peak, correlation[row, (col + 1) % WIDTH])
    dy_sub = peak_offset(correlation[row - 1, col], peak, correlation[(row + 1) % HEIGHT, col])
    rows = np.arange(row - 3, row + 4) % HEIGHT
    cols = np.arange(col - 3, col + 4) % WIDTH
    correlation[np.ix_(rows, cols)] = 0.0
    if peak < 1.2 * correlation.max() or peak < correlation.mean() + 8 * correlation.std():
        return None, None, 0.0

    quality = overlap_quality(reference, frame, dx, dy)
    if quality < MIN_QUALITY:
        return None, None, quality
    return float(dx + dx_sub), float(dy + dy_sub), quality


def motion_rows(raw_path, manifest):
    window = np.outer(np.hanning(HEIGHT), np.hanning(WIDTH))
    warmup_end = manifest[0][1] + WARMUP_NS
    candidate = None
    candidate_streak = 0
    reference = None
    reference_seq = None
    rows = []
    with raw_path.open("rb") as source:
        for seq, rx_ns in manifest:
            raw_frame = source.read(WIDTH * HEIGHT)
            if len(raw_frame) != WIDTH * HEIGHT:
                raise ValueError("scene.y8 ended inside a frame")
            frame = np.frombuffer(raw_frame, dtype=np.uint8).reshape(HEIGHT, WIDTH).astype(np.float32)
            frame_fft = spectrum(frame, window)
            dx, dy, quality = None, None, 0.0
            if rx_ns < warmup_end:
                if frame_fft is None:
                    candidate = None
                    candidate_streak = 0
                elif reference is None:
                    if candidate is not None:
                        cx, cy, _ = match(candidate[1], frame, candidate[2], frame_fft)
                        if cx is None or np.hypot(cx, cy) > MAX_WARMUP_SHIFT_PX:
                            candidate = None
                    if candidate is None:
                        candidate = (seq, frame, frame_fft)
                        candidate_streak = 0
                    candidate_streak += 1
                    if candidate_streak >= STABLE_REFERENCE_FRAMES:
                        reference_seq, ref_frame, ref_fft = candidate
                        reference = (ref_frame, ref_fft)
            elif reference is not None and frame_fft is not None:
                dx, dy, quality = match(reference[0], frame, reference[1], frame_fft)
            rows.append((seq, rx_ns, dx, dy, quality, int(dx is not None)))
        if source.read(1):
            raise ValueError("scene.y8 has trailing data")
    return rows, reference_seq, warmup_end


def summarize(rows, reference_seq, warmup_end):
    usable = [(row[2], row[3], row[4]) for row in rows if row[5]]
    warmup_frames = sum(row[1] < warmup_end for row in rows)
    eligible = len(rows) - warmup_frames
    summary = {
        "frames_total": len(rows),
        "warmup_frames": warmup_frames,
        "usable_frames": len(usable),
        "usable_fraction": len(usable) / eligible if eligible else None,
        "reference_seq": reference_seq,
        "relative_motion_px": None,
        "first_last_delta_px": None,
        "quality": None,
    }
    if usable:
        dx, dy, quality = np.asarray(usable).T
        summary["relative_motion_px"] = {
            "dx": dict(min=float(dx.min()), max=float(dx.max()), span=float(np.ptp(dx))),
            "dy": dict(min=float(dy.min()), max=float(dy.max()), span=float(np.ptp(dy))),
            "max_distance": float(np.hypot(dx, dy).max()),
        }
        if len(usable) > 1:
            delta_x, delta_y = float(dx[-1] - dx[0]), float(dy[-1] - dy[0])
            summary["first_last_delta_px"] = {
                "dx": delta_x,
                "dy": delta_y,
                "distance": float(np.hypot(delta_x, delta_y)),
            }
        summary["quality"] = dict(
            min=float(quality.min()), median=float(np.median(quality)), max=float(quality.max())
        )
    return summary


def analyze(run_dir):
    manifest = read_manifest(run_dir / "scene.csv")
    raw_path = run_dir / "scene.y8"
    if raw_path.stat().st_size != len(manifest) * WIDTH * HEIGHT:
        raise ValueError("scene.y8 byte count does not match scene.csv frame count")
    rows, reference_seq, warmup_end = motion_rows(raw_path, manifest)
    summary = summarize(rows, reference_seq, warmup_end)
    with (run_dir / "motion.csv").open("w", encoding="utf-8", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(["seq", "rx_ns", "dx", "dy", "quality", "valid"])
        writer.writerows(rows)
    with (run_dir / "scene-summary.json").open("w", encoding="utf-8") as output:
        json.dump(summary, output, indent=2, allow_nan=False)
        output.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    args = parser.parse_args()
    if np is None:
        parser.exit(1, "analyze_scene: NumPy is required\n")
    try:
        analyze(args.run_dir)
    except (OSError, ValueError, csv.Error) as error:
        parser.exit(1, f"analyze_scene: {error}\n")


if __name__ == "__main__":
    main()
