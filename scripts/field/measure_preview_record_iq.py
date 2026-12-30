"""Measure CIEDE2000 consistency between a Studio JPEG and a corresponding H.264 frame."""

import argparse
import csv
import http.client
import json
import math
import os
from pathlib import Path, PureWindowsPath
import re
import subprocess
import sys
import tempfile
import time
from urllib.parse import urlsplit

if __package__:
    from . import iq_eval
else:
    import iq_eval


WIDTH, HEIGHT = 640, 360
RGB_BYTES = WIDTH * HEIGHT * 3
STREAM_FIELDS = ("codec_name", "width", "height", "pix_fmt", "color_range", "color_space",
                 "color_transfer", "color_primaries")
PROFILES = ("standard", "flat", "cinema_warm", "portrait")
HTTP_BODY_LIMIT = 16 * 1024 * 1024
JPEG_PTS_TAG = b"EP-PTS\x00"


def parse_grid(value):
    match = re.fullmatch(r"([1-9][0-9]?)x([1-9][0-9]?)", value, re.IGNORECASE)
    if match:
        rows, cols = map(int, match.groups())
        if rows <= 16 and cols <= 16:
            return rows, cols
    raise argparse.ArgumentTypeError("grid must be RxC with 1 to 16 rows and columns")


def local_path(value):
    path = Path(value)
    if ".." in path.parts or ".." in PureWindowsPath(value).parts:
        raise ValueError(f"parent traversal rejected: {value}")
    return path


def parse_studio_url(value):
    if any(char.isspace() or ord(char) < 32 or ord(char) == 127 for char in value):
        raise ValueError("invalid characters in Studio URL")
    url = urlsplit(value)
    if (url.scheme not in ("http", "https") or not url.hostname or url.username is not None
            or url.password is not None or url.port == 0 or url.path not in ("", "/")
            or any(char in value for char in "\\%?#")):
        raise ValueError("Studio URL must be an HTTP or HTTPS origin, such as http://127.0.0.1:8080")
    return url


def sample_patches(rgb, grid):
    if len(rgb) != RGB_BYTES:
        raise ValueError(f"expected {RGB_BYTES} RGB bytes, got {len(rgb)}")
    rows, cols = grid
    inset_x, inset_y = WIDTH // 10, HEIGHT // 10
    inner_width, inner_height = WIDTH - 2 * inset_x, HEIGHT - 2 * inset_y
    patches = []
    for row in range(rows):
        top = inset_y + (4 * row + 1) * inner_height // (4 * rows)
        bottom = inset_y + (4 * row + 3) * inner_height // (4 * rows)
        for col in range(cols):
            left = inset_x + (4 * col + 1) * inner_width // (4 * cols)
            right = inset_x + (4 * col + 3) * inner_width // (4 * cols)
            sums = [0, 0, 0]
            for y in range(top, bottom):
                line = rgb[(y * WIDTH + left) * 3:(y * WIDTH + right) * 3]
                for channel in range(3):
                    sums[channel] += sum(line[channel::3])
            count = (right - left) * (bottom - top)
            patches.append([round(total / count) for total in sums])
    return patches


def parse_ffprobe(data):
    document = json.loads(data)
    streams = document.get("streams") if isinstance(document, dict) else None
    if not isinstance(streams, list) or not streams or not isinstance(streams[0], dict):
        raise ValueError("ffprobe returned no video stream metadata")
    return {field: streams[0].get(field) for field in STREAM_FIELDS}


def probe_recording(recording):
    result = subprocess.run(
        ["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
         "stream=" + ",".join(STREAM_FIELDS), "-of", "json", str(recording)],
        check=True, capture_output=True, timeout=30,
    )
    return parse_ffprobe(result.stdout)


def decode_rgb(source, frame_index=0):
    filters = "scale=640:360:flags=area"
    if frame_index:
        filters = f"select=eq(n\\,{frame_index}),{filters}"
    result = subprocess.run(
        ["ffmpeg", "-v", "error", "-i", str(source), "-vf", filters,
         "-frames:v", "1", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
        check=True, capture_output=True, timeout=30,
    )
    if len(result.stdout) != RGB_BYTES:
        raise ValueError(f"{source}: expected {RGB_BYTES} decoded RGB bytes, got {len(result.stdout)}")
    return result.stdout


def jpeg_capture_timestamp(preview):
    with preview.open("rb") as stream:
        if stream.read(2) != b"\xff\xd8":
            return None
        while stream.read(1) == b"\xff":
            marker = stream.read(1)
            while marker == b"\xff":
                marker = stream.read(1)
            if not marker or marker in (b"\x00", b"\xd9", b"\xda"):
                break
            if marker == b"\x01" or b"\xd0" <= marker <= b"\xd7":
                continue
            length = stream.read(2)
            if len(length) != 2:
                break
            size = int.from_bytes(length, "big") - 2
            if size < 0:
                break
            if marker == b"\xef" and size == len(JPEG_PTS_TAG) + 8:
                payload = stream.read(size)
                if len(payload) == size and payload.startswith(JPEG_PTS_TAG):
                    return int.from_bytes(payload[len(JPEG_PTS_TAG):], "big")
            else:
                stream.seek(size, os.SEEK_CUR)
    return None


def match_capture_timestamp(preview, recording):
    stamp = jpeg_capture_timestamp(preview)
    if stamp is None:
        return 0, {}
    metadata = {"capture_ts_ns": stamp}
    try:
        sidecar = iq_eval.checked_path(recording.with_suffix(".pts.csv"))
    except FileNotFoundError:
        return 0, metadata
    best_index, best_delta = 0, None
    with sidecar.open(newline="", encoding="utf-8") as stream:
        for index, row in enumerate(csv.DictReader(stream)):
            try:
                capture = int(row["capture_mono_ns"])
            except (KeyError, TypeError, ValueError):
                continue
            if not 0 <= capture < 1 << 64:
                continue
            delta = capture - stamp
            if best_delta is None or abs(delta) < abs(best_delta):
                best_index, best_delta = index, delta
    if best_delta is not None:
        metadata.update(pts_delta_ms=best_delta / 1_000_000, sync_warning=abs(best_delta) > 150_000_000)
    return best_index, metadata


def measure(preview_rgb, recording_rgb, grid, limit):
    preview = sample_patches(preview_rgb, grid)
    recording = sample_patches(recording_rgb, grid)
    ramp = sorted((0.2126 * r + 0.7152 * g + 0.0722 * b) / 255 for r, g, b in preview)
    if len(ramp) < 3:
        ramp = [ramp[0], sum(ramp) / len(ramp), ramp[-1]]
    data = {"samples": recording, "grayscale": ramp, "preview": preview, "recording": recording}
    result = iq_eval.score(data, {"references": preview}, limit, limit)
    # The sorted scene luma is descriptive. Consistency is gated by the paired patches.
    result["passed"] = result["consistency_mean_de"] <= limit
    _, cols = grid
    patches = []
    for index, (ref, sample) in enumerate(zip(preview, recording)):
        delta = iq_eval.delta_e_2000(iq_eval.srgb_to_lab(ref), iq_eval.srgb_to_lab(sample))
        patches.append({"row": index // cols + 1, "col": index % cols + 1,
                        "preview_rgb": ref, "recording_rgb": sample, "delta_e_2000": delta})
    return result, patches


def atomic_write(path, contents):
    path = iq_eval.checked_path(path, optional_leaf=True)
    pending = None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
            pending = Path(stream.name)
            stream.write(contents)
        os.replace(pending, iq_eval.checked_path(path, optional_leaf=True))
    finally:
        if pending is not None:
            pending.unlink(missing_ok=True)


def write_reports(directory, preview, recording, profile, grid, metadata, result, patches, sync=None):
    directory = iq_eval.checked_path(local_path(directory), directory=True, create=True)
    inputs = {preview.absolute(), recording.absolute()}
    json_path = iq_eval.checked_path(directory / "PREVIEW_RECORD_IQ.json", optional_leaf=True)
    md_path = iq_eval.checked_path(directory / "PREVIEW_RECORD_IQ.md", optional_leaf=True)
    if inputs.intersection((json_path, md_path)):
        raise ValueError("report path overlaps an input file")
    rows, cols = grid
    sync = sync or {}
    report = {**result, **sync, "grid": f"{rows}x{cols}", "profile": profile, "preview_jpg": str(preview),
              "recording_h264": str(recording), "vui": metadata, "patches": patches}
    status = "PASS" if result["passed"] else "FAIL"
    lines = ["# Preview and recording color consistency", "", f"**{status}**", "",
             f"- Profile — {profile or 'unknown'}", f"- Grid — {rows}x{cols}",
             f"- Preview JPEG — {preview}", f"- Recording H.264 — {recording}",
             f"- Mean ΔE2000 — {result['consistency_mean_de']:.6f}",
             f"- Maximum allowed mean ΔE2000 — {result['max_consistency_de']:.6f}",
             f"- Maximum ΔE2000 — {result['max_delta_e']:.6f}",
             f"- Mean neutral ΔC — {result['mean_delta_c']:.6f}",
             "", "## Recording stream metadata", ""]
    lines.extend(f"- {key} — {value if value is not None else 'missing'}" for key, value in metadata.items())
    if sync:
        lines.extend(["", "## Capture synchronization", "",
                      f"- JPEG capture timestamp (capture_ts_ns) — {sync['capture_ts_ns']}"])
        if "pts_delta_ms" in sync:
            lines.append(f"- Recording minus JPEG capture (pts_delta_ms) — {sync['pts_delta_ms']:.3f} ms")
            lines.append(f"- sync_warning — {str(sync['sync_warning']).lower()}")
    lines.extend(["", "## Interior patches", "", "| Row | Column | Preview RGB | Recording RGB | ΔE2000 |",
                  "| --- | --- | --- | --- | --- |"])
    for patch in patches:
        lines.append(f"| {patch['row']} | {patch['col']} | {patch['preview_rgb']} | "
                     f"{patch['recording_rgb']} | {patch['delta_e_2000']:.6f} |")
    iq_eval.write_reports(directory, result, inputs)
    atomic_write(json_path, (json.dumps(report, indent=2, allow_nan=False) + "\n").encode("utf-8"))
    atomic_write(md_path, ("\n".join(lines) + "\n").encode("utf-8"))


def studio_request(url, endpoint, payload=None):
    connection_type = http.client.HTTPSConnection if url.scheme == "https" else http.client.HTTPConnection
    connection = connection_type(url.hostname, url.port, timeout=10)
    try:
        if payload is None:
            connection.request("GET", endpoint)
        else:
            connection.request("POST", endpoint, json.dumps(payload), {"Content-Type": "application/json"})
        with connection.getresponse() as response:
            if response.status != 200:
                raise ValueError(f"Studio {endpoint} returned HTTP {response.status}")
            body = response.read(HTTP_BODY_LIMIT + 1)
            if len(body) > HTTP_BODY_LIMIT:
                raise ValueError(f"Studio {endpoint} response exceeds {HTTP_BODY_LIMIT} bytes")
            if endpoint == "/api/snapshot":
                if not body.startswith(b"\xff\xd8"):
                    raise ValueError("Studio /api/snapshot did not contain JPEG data")
                return body
            return json.loads(body)
    finally:
        connection.close()


def recording_from_reply(reply, directory):
    if not isinstance(reply, dict):
        raise ValueError("expected a Studio recording object")
    for key in ("recording_h264", "recording_path", "path", "name"):
        value = reply.get(key)
        if not isinstance(value, str) or not value:
            continue
        candidate = local_path(value)
        if candidate.suffix.lower() != ".h264":
            continue
        if directory is not None:
            # Map a Studio-side path to the explicitly supplied local directory.
            candidate = directory / PureWindowsPath(value).name
        try:
            return iq_eval.checked_path(candidate)
        except FileNotFoundError:
            continue
    return None


def capture_live(url, output, profile, duration, recordings_dir):
    status = studio_request(url, "/api/status")
    if isinstance(status, dict) and status.get("recording") is True:
        raise ValueError("Studio is already recording; refusing to interrupt another session")
    if profile is not None:
        studio_request(url, "/api/isp/profile", {"profile": profile})
        # Profile updates apply asynchronously on the next media frames.
        time.sleep(0.3)
    jpeg = studio_request(url, "/api/snapshot")
    before_names = set()
    try:
        prior_listings = studio_request(url, "/api/recordings")
        if isinstance(prior_listings, list):
            before_names = {item.get("name") for item in prior_listings if isinstance(item, dict) and item.get("name")}
    except (OSError, ValueError, http.client.HTTPException):
        pass
    existing = set(recordings_dir.iterdir()) if recordings_dir is not None else set()
    started = studio_request(url, "/api/record/start", {})
    if not isinstance(started, dict) or started.get("recording") is not True:
        raise ValueError("Studio did not start recording")
    try:
        if started.get("simulated"):
            raise ValueError("Studio returned a simulated recording")
        time.sleep(duration)
    finally:
        stopped = studio_request(url, "/api/record/stop", {})
    if not isinstance(stopped, dict) or stopped.get("recording") is not False:
        raise ValueError("Studio did not confirm recording stopped")
    def fresh_only(candidate):
        if candidate is None:
            return None
        if candidate.name in before_names or (recordings_dir is not None and candidate in existing):
            return None
        return candidate
    recording = (fresh_only(recording_from_reply(stopped, recordings_dir))
                 or fresh_only(recording_from_reply(started, recordings_dir)))
    if recording is None:
        try:
            listings = studio_request(url, "/api/recordings")
        except (OSError, ValueError, http.client.HTTPException):
            if recordings_dir is None:
                raise
            listings = []
        if not isinstance(listings, list):
            raise ValueError("expected a Studio recording list")
        for item in listings:
            if isinstance(item, dict) and item.get("name") not in before_names:
                candidate = fresh_only(recording_from_reply(item, recordings_dir))
                if candidate is not None:
                    recording = candidate
                    break
        if recording is None and recordings_dir is not None:
            files = (path for path in recordings_dir.iterdir()
                     if path not in existing and path.suffix.lower() == ".h264"
                     and not path.is_symlink() and path.is_file())
            latest = max(files, default=None, key=lambda path: (path.stat().st_mtime_ns, path.name))
            if latest is not None:
                recording = iq_eval.checked_path(latest)
    if recording is None:
        raise ValueError("no new Studio .h264 recording was found; supply --recordings-dir")
    preview = output / "preview.jpg"
    atomic_write(preview, jpeg)
    return preview, recording


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview-jpg")
    parser.add_argument("--recording-h264")
    parser.add_argument("--studio-url")
    parser.add_argument("--recordings-dir")
    parser.add_argument("--duration-s", type=float, default=1.2)
    parser.add_argument("--profile", choices=PROFILES)
    parser.add_argument("--out", required=True)
    parser.add_argument("--grid", type=parse_grid, default="4x6")
    parser.add_argument("--max-consistency-de", type=float, default=5.0)
    args = parser.parse_args(argv)
    if args.studio_url is None and (not args.preview_jpg or not args.recording_h264):
        parser.error("offline mode requires --preview-jpg and --recording-h264")
    if args.studio_url is not None and (args.preview_jpg is not None or args.recording_h264 is not None):
        parser.error("--studio-url and offline input paths are mutually exclusive")
    try:
        limit = args.max_consistency_de
        if not math.isfinite(limit) or limit < 0:
            raise ValueError("--max-consistency-de must be finite and nonnegative")
        output = local_path(args.out)
        if args.studio_url is not None:
            url = parse_studio_url(args.studio_url)
            if not math.isfinite(args.duration_s) or args.duration_s <= 0:
                raise ValueError("--duration-s must be finite and positive")
            directory = (iq_eval.checked_path(local_path(args.recordings_dir), directory=True)
                         if args.recordings_dir is not None else None)
            output = iq_eval.checked_path(output, directory=True, create=True)
            preview, recording = capture_live(url, output, args.profile, args.duration_s, directory)
        else:
            preview = iq_eval.checked_path(local_path(args.preview_jpg))
            recording = iq_eval.checked_path(local_path(args.recording_h264))
        metadata = probe_recording(recording)
        index, sync = match_capture_timestamp(preview, recording)
        result, patches = measure(decode_rgb(preview), decode_rgb(recording, index), args.grid, limit)
        write_reports(output, preview, recording, args.profile, args.grid, metadata, result, patches, sync)
        print(f"Preview vs. recording mean ΔE2000 {result['consistency_mean_de']:.6f} "
              f"({'PASS' if result['passed'] else 'FAIL'})")
        return 0 if result["passed"] else 1
    except (OSError, ValueError, subprocess.SubprocessError, http.client.HTTPException, RecursionError) as error:
        if isinstance(error, subprocess.CalledProcessError) and error.stderr:
            print(error.stderr.decode("utf-8", errors="replace").strip(), file=sys.stderr)
        print(f"Preview and recording evaluation failed: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
