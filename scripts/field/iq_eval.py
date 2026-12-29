"""Score aligned sRGB patch arrays and a normalized, evenly spaced grayscale ramp."""

import argparse
import json
import math
import os
from pathlib import Path
import stat
import sys
import tempfile


def srgb_to_lab(rgb):
    def linear(code):
        v = code / 255
        return v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4

    def curve(v):
        d = 6 / 29
        return v ** (1 / 3) if v > d ** 3 else v / (3 * d * d) + 4 / 29

    r, g, b = map(linear, rgb)
    x = curve((0.4124564 * r + 0.3575761 * g + 0.1804375 * b) / 0.95047)
    y = curve(0.2126729 * r + 0.7151522 * g + 0.0721750 * b)
    z = curve((0.0193339 * r + 0.1191920 * g + 0.9503041 * b) / 1.08883)
    return 116 * y - 16, 500 * (x - y), 200 * (y - z)


def delta_e_2000(reference, sample):
    def chroma_weight(chroma):
        power = chroma ** 7
        return math.sqrt(power / (power + 25 ** 7))

    def hue(a, b):
        return math.degrees(math.atan2(b, a)) % 360 if a or b else 0

    l1, a1, b1 = reference
    l2, a2, b2 = sample
    g = 0.5 * (1 - chroma_weight((math.hypot(a1, b1) + math.hypot(a2, b2)) / 2))
    a1 *= 1 + g
    a2 *= 1 + g
    c1, c2 = math.hypot(a1, b1), math.hypot(a2, b2)
    h1, h2 = hue(a1, b1), hue(a2, b2)
    h_sum = h1 + h2
    if not c1 or not c2:
        dh, mean_h = 0, h_sum
    else:
        dh = h2 - h1
        if abs(dh) <= 180 + 1e-12:
            mean_h = h_sum / 2
        else:
            dh += -360 if dh > 180 else 360
            mean_h = (h_sum + (360 if h_sum < 360 else -360)) / 2

    mean_c = (c1 + c2) / 2
    l_offset = (l1 + l2) / 2 - 50
    rad = math.radians
    t = (1 - 0.17 * math.cos(rad(mean_h - 30)) + 0.24 * math.cos(rad(2 * mean_h))
         + 0.32 * math.cos(rad(3 * mean_h + 6)) - 0.20 * math.cos(rad(4 * mean_h - 63)))
    s_l = 1 + 0.015 * l_offset ** 2 / math.sqrt(20 + l_offset ** 2)
    s_c = 1 + 0.045 * mean_c
    s_h = 1 + 0.015 * mean_c * t
    r_t = -2 * chroma_weight(mean_c) * math.sin(rad(60 * math.exp(-((mean_h - 275) / 25) ** 2)))
    l_term = (l2 - l1) / s_l
    c_term = (c2 - c1) / s_c
    h_term = 2 * math.sqrt(c1 * c2) * math.sin(rad(dh) / 2) / s_h
    return math.sqrt(l_term ** 2 + c_term ** 2 + h_term ** 2 + r_t * c_term * h_term)


def checked_path(path, *, directory=False, create=False, optional_leaf=False):
    path = Path(path).absolute()
    if ".." in path.parts:
        raise ValueError(f"parent traversal rejected: {path}")
    current = Path(path.anchor)
    for index, component in enumerate(path.parts):
        if index:
            current /= component
        leaf = index == len(path.parts) - 1
        expect_directory = directory or not leaf
        try:
            info = os.lstat(current)
        except FileNotFoundError:
            if create and expect_directory:
                current.mkdir(exist_ok=True)
                info = os.lstat(current)
            elif leaf and optional_leaf:
                return path
            else:
                raise
        reparse = getattr(info, "st_file_attributes", 0) & getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0)
        if stat.S_ISLNK(info.st_mode) or reparse:
            raise ValueError(f"symlinked path rejected: {current}")
        expected_type = stat.S_ISDIR if expect_directory else stat.S_ISREG
        if not expected_type(info.st_mode):
            raise ValueError(f"unexpected path type: {current}")
    return path


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key: {key}")
        result[key] = value
    return result


def finite_number(token):
    number = float(token)
    if not math.isfinite(number):
        raise ValueError("non-finite JSON number")
    return number


def read_object(path):
    with checked_path(path).open(encoding="utf-8") as source:
        data = json.load(source, object_pairs_hook=unique_object,
                         parse_float=finite_number, parse_constant=finite_number)
    if type(data) is not dict:
        raise ValueError("expected JSON object")
    return data


def rgb_patches(data, field, count=None):
    patches = data.get(field)
    if (type(patches) is not list or not patches or (count is not None and len(patches) != count)
            or any(type(rgb) is not list or len(rgb) != 3 or
                   any(type(code) is not int or not 0 <= code <= 255 for code in rgb)
                   for rgb in patches)):
        raise ValueError(f"{field} must be an aligned array of RGB byte triples")
    return patches


def score(data, reference, max_mean_de, max_consistency_de):
    fields = {"references", "samples", "grayscale", "preview", "recording"}
    if set(data) - fields or set(reference) != {"references"}:
        raise ValueError("unknown or missing IQ report input fields")
    refs = rgb_patches(reference, "references")
    samples = rgb_patches(data, "samples", len(refs))
    ramp = data.get("grayscale")
    if (type(ramp) is not list or len(ramp) < 3 or
            any(type(value) not in (int, float) or not 0 <= value <= 1 for value in ramp)):
        raise ValueError("grayscale must contain at least three normalized luma values")
    monotonic = all(a <= b for a, b in zip(ramp, ramp[1:]))
    points = [(math.log(i / (len(ramp) - 1)), math.log(level))
              for i, level in enumerate(ramp[1:-1], start=1) if level > 0]
    gamma = rms_error = None
    if points:
        gamma = sum(x * y for x, y in points) / sum(x * x for x, _ in points)
        expected = [0] + [(i / (len(ramp) - 1)) ** gamma for i in range(1, len(ramp))]
        rms_error = math.sqrt(sum((a - b) ** 2 for a, b in zip(expected, ramp)) / len(ramp))

    pairs = list(zip(map(srgb_to_lab, refs), map(srgb_to_lab, samples)))
    distances = [delta_e_2000(ref, sample) for ref, sample in pairs]
    neutral = [math.hypot(sample[1] - ref[1], sample[2] - ref[2])
               for rgb, (ref, sample) in zip(refs, pairs) if rgb[0] == rgb[1] == rgb[2]]
    consistency = None
    if "preview" in data or "recording" in data:
        preview = rgb_patches(data, "preview", len(refs))
        recording = rgb_patches(data, "recording", len(refs))
        consistency = sum(delta_e_2000(a, b) for a, b in
                          zip(map(srgb_to_lab, preview), map(srgb_to_lab, recording))) / len(refs)
    mean_de = sum(distances) / len(distances)
    passed = monotonic and gamma is not None and mean_de <= max_mean_de and (
        consistency is None or consistency <= max_consistency_de)
    return {
        "passed": passed, "patch_count": len(refs), "mean_delta_e": mean_de,
        "max_delta_e": max(distances), "mean_delta_c": sum(neutral) / len(neutral) if neutral else 0.0,
        "grayscale_monotonic": monotonic, "grayscale_gamma": gamma,
        "grayscale_rms_error": rms_error, "consistency_mean_de": consistency,
        "max_mean_de": max_mean_de, "max_consistency_de": max_consistency_de,
    }


def write_reports(directory, result, inputs):
    directory = checked_path(directory, directory=True, create=True)
    json_path = checked_path(directory / "IQ_REPORT.json", optional_leaf=True)
    md_path = checked_path(directory / "IQ_REPORT.md", optional_leaf=True)
    if json_path in inputs or md_path in inputs:
        raise ValueError("report path overlaps an input file")
    status = "PASS" if result["passed"] else "FAIL"
    lines = ["# IQ report", "", f"**{status}**", ""]
    for key, value in result.items():
        if key != "passed" and value is not None:
            display = f"{value:.6g}" if isinstance(value, float) else str(value)
            lines.append(f"- {key} — {display}")
    reports = ((json_path, json.dumps(result, indent=2, allow_nan=False) + "\n"),
               (md_path, "\n".join(lines) + "\n"))
    pending = []
    try:
        for path, contents in reports:
            with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", newline="\n",
                                             dir=directory, delete=False) as stream:
                pending.append((Path(stream.name), path))
                stream.write(contents)
        for temp, path in pending:
            os.replace(temp, checked_path(path, optional_leaf=True))
    finally:
        for temp, _ in pending:
            temp.unlink(missing_ok=True)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog="Input keys: references, samples, grayscale, and optional paired preview/recording. "
               "--reference takes an object with a references array and replaces inline references.")
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--reference", type=Path)
    parser.add_argument("--max-mean-de", type=float, default=5.0)
    parser.add_argument("--max-consistency-de", type=float, default=3.0)
    try:
        args = parser.parse_args(argv)
        limits = (args.max_mean_de, args.max_consistency_de)
        if any(not math.isfinite(limit) or limit < 0 for limit in limits):
            raise ValueError("thresholds must be finite and nonnegative")
        data = read_object(args.input)
        inputs = {args.input.absolute()}
        if args.reference is not None:
            reference = read_object(args.reference)
            inputs.add(args.reference.absolute())
            if "references" in data:
                rgb_patches(data, "references")
        else:
            reference = {"references": data.get("references")}
        result = score(data, reference, *limits)
        write_reports(args.out, result, inputs)
        return 0 if result["passed"] else 1
    except SystemExit as error:
        return 1 if error.code else 0
    except (OSError, ValueError, RecursionError) as error:
        print(f"IQ evaluation failed: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
