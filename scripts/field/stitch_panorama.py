"""Build a horizontal contact strip from a Studio panorama manifest."""

import argparse
from contextlib import contextmanager
import json
from pathlib import Path, PurePosixPath, PureWindowsPath
import sys
import tempfile


def load_manifest(manifest):
    data = json.loads(manifest.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or data.get("mode") != "panorama":
        raise ValueError("manifest mode must be panorama")
    shots = data.get("shots")
    if not isinstance(shots, list) or not shots:
        raise ValueError("manifest must contain a non-empty shots list")
    directory = manifest.resolve().parent
    paths = []
    for shot in shots:
        if not isinstance(shot, str) or not shot or "\0" in shot or "\\" in shot:
            raise ValueError("shots must use regular relative filenames")
        relative = PurePosixPath(shot)
        if (not relative.parts or relative.is_absolute() or PureWindowsPath(shot).drive
                or ".." in relative.parts):
            raise ValueError(f"invalid relative shot filename: {shot!r}")
        path = directory.joinpath(*relative.parts)
        if path.is_symlink() or not path.resolve().is_relative_to(directory):
            raise ValueError(f"shot must be a regular file inside the manifest directory: {shot!r}")
        paths.append(path)
    return shots, paths


@contextmanager
def atomic_target(path):
    with tempfile.NamedTemporaryFile(dir=path.parent, suffix=path.suffix, delete=False) as file:
        temp = Path(file.name)
    try:
        yield temp
        temp.replace(path)
    finally:
        temp.unlink(missing_ok=True)


def strip_size(sizes, overlap):
    widths, heights = zip(*sizes)
    if overlap and len(widths) > 1 and overlap >= min(widths):
        raise ValueError("overlap must be smaller than the narrowest shot")
    return sum(widths) - overlap * (len(widths) - 1), max(heights)


def pillow_strip(Image, paths, out, overlap):
    images = []
    for path in paths:
        with Image.open(path) as source:
            images.append(source.convert("RGB"))
    size = strip_size([image.size for image in images], overlap)
    strip = Image.new("RGB", size)
    if overlap and len(images) > 1:
        ramp = Image.new("L", (overlap, 1))
        ramp.putdata([round(255 * (i + 1) / (overlap + 1)) for i in range(overlap)])
    x = previous_height = 0
    for image in images:
        common_height = min(previous_height, image.height)
        if overlap and common_height:
            box = (x, 0, x + overlap, common_height)
            edge = Image.composite(image.crop((0, 0, overlap, common_height)), strip.crop(box),
                                   ramp.resize((overlap, common_height)))
            strip.paste(image, (x, 0))
            strip.paste(edge, (x, 0))
        else:
            strip.paste(image, (x, 0))
        x += image.width - overlap
        previous_height = image.height
    strip.save(out)
    return size


def opencv_strip(cv2, np, paths, out, overlap):
    images = []
    for path in paths:
        image = cv2.imdecode(np.frombuffer(path.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f"cannot decode shot: {path.name}")
        images.append(image)
    width, height = strip_size([(image.shape[1], image.shape[0]) for image in images], overlap)
    strip = np.zeros((height, width, 3), dtype=np.uint8)
    if overlap and len(images) > 1:
        ramp = (np.arange(1, overlap + 1) / (overlap + 1))[None, :, None]
    x = previous_height = 0
    for image in images:
        h, w = image.shape[:2]
        common_height = min(h, previous_height)
        region = strip[:h, x:x + w]
        if overlap and common_height:
            edge = np.rint((1 - ramp) * region[:common_height, :overlap]
                           + ramp * image[:common_height, :overlap])
            region[:] = image
            region[:common_height, :overlap] = edge
        else:
            region[:] = image
        x += w - overlap
        previous_height = h
    ok, data = cv2.imencode(out.suffix.lower(), strip)
    if not ok:
        raise ValueError("cannot encode panorama strip")
    out.write_bytes(data.tobytes())
    return width, height


def stitch(paths, out, overlap):
    try:
        from PIL import Image
    except ImportError:
        try:
            import cv2
            import numpy as np
        except ImportError as exc:
            raise ValueError("install Pillow or OpenCV to stitch images, or use --dry-run") from exc
        with atomic_target(out) as temp:
            try:
                return opencv_strip(cv2, np, paths, temp, overlap)
            except cv2.error as exc:
                raise ValueError(f"OpenCV could not stitch the shots: {exc}") from exc
    with atomic_target(out) as temp:
        return pillow_strip(Image, paths, temp, overlap)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--report", type=Path)
    parser.add_argument("--overlap-px", type=int, default=0)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)
    report = dict(shot_count=0, output_size=None, missing_shots=[], status="error")
    report_path = args.report
    try:
        if report_path and report_path.resolve() in (args.manifest.resolve(), args.out.resolve()):
            report_path = None
            raise ValueError("report path must differ from the manifest and output paths")
        shots, paths = load_manifest(args.manifest)
        report["shot_count"] = len(paths)
        source_paths = {path.resolve() for path in paths} | {args.manifest.resolve()}
        if report_path and report_path.resolve() in source_paths:
            report_path = None
            raise ValueError("report path must differ from the input shots")
        report["missing_shots"] = [shot for shot, path in zip(shots, paths) if not path.is_file()]
        if report["missing_shots"]:
            raise ValueError("missing or non-regular shots: " + ", ".join(report["missing_shots"]))
        if args.out.suffix.lower() not in (".png", ".jpg", ".jpeg") or args.overlap_px < 0:
            raise ValueError("output must be PNG or JPEG and overlap must be nonnegative")
        if args.out.resolve() in source_paths:
            raise ValueError("output path must differ from the input shots and manifest")
        if args.dry_run:
            report["status"] = "dry_run"
        else:
            report["output_size"] = stitch(paths, args.out, args.overlap_px)
            report["status"] = "ok"
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"stitch_panorama: {exc}", file=sys.stderr)
    try:
        result = json.dumps(report, indent=2) + "\n"
        if report_path:
            with atomic_target(report_path) as temp:
                temp.write_text(result, encoding="utf-8")
        print(result, end="")
    except OSError as exc:
        print(f"stitch_panorama: cannot write report: {exc}", file=sys.stderr)
        return 1
    return int(report["status"] == "error")


if __name__ == "__main__":
    sys.exit(main())
