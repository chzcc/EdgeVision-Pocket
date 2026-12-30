"""Measure the X5 media bridge in active and eco phases without opening the gimbal."""

import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
from queue import Empty, Queue
import subprocess
import sys
import tempfile
import threading
import time


FRESH_NS = 150_000_000
SAMPLE_SYSTEM_S = 0.25


def stats(values):
    ordered = sorted(value for value in values if value is not None)
    if not ordered:
        return dict(p50=None, p95=None, max=None)
    return dict(p50=ordered[math.ceil(len(ordered) * 0.50) - 1],
                p95=ordered[math.ceil(len(ordered) * 0.95) - 1], max=ordered[-1])


def counter_delta(samples, name):
    values = [sample[name] for sample in samples if sample.get(name) is not None]
    reset = any(current < previous for previous, current in zip(values, values[1:]))
    delta = values[-1] - values[0] if len(values) >= 2 and not reset else None
    return delta, reset


def summarize(samples):
    duration = (samples[-1]["mono_ns"] - samples[0]["mono_ns"]) / 1e9 if len(samples) >= 2 else 0
    infer_count, infer_reset = counter_delta(samples, "infer_frames")
    jpeg_count, jpeg_reset = counter_delta(samples, "jpeg_frames")
    drops, drops_reset = counter_delta(samples, "preview_drops")
    _, frame_reset = counter_delta(samples, "frame_id")
    result = dict(samples=len(samples), elapsed_s=duration,
                  stale_samples=sum((sample.get("frame_age_ms") or 0) > FRESH_NS / 1e6 for sample in samples),
                  power_mode=dict(sorted(Counter(s["power_mode"] for s in samples if s.get("power_mode")).items())),
                  bpu_fps=infer_count / duration if duration > 0 and infer_count is not None else None,
                  jpeg_fps=jpeg_count / duration if duration > 0 and jpeg_count is not None else None,
                  preview_drops=drops, counter_reset=infer_reset or jpeg_reset or drops_reset or frame_reset)
    for metric in ("frame_age_ms", "infer_ms", "cpu_percent", "rss_kib", "temp_c"):
        result[metric] = stats(sample.get(metric) for sample in samples)
    return result


class ProcessMetrics:
    def __init__(self, pid):
        self.proc = Path("/proc") / str(pid)
        self.previous = None

    def sample(self, now):
        metrics = dict(cpu_percent=None, rss_kib=None, temp_c=None)
        if not sys.platform.startswith("linux"):
            return metrics
        try:
            # comm can contain spaces and parentheses, so split only after its closing delimiter.
            fields = (self.proc / "stat").read_text().rsplit(")", 1)[1].split()
            cpu_s = (int(fields[11]) + int(fields[12])) / os.sysconf("SC_CLK_TCK")
            if self.previous is not None and now > self.previous[0]:
                metrics["cpu_percent"] = 100 * (cpu_s - self.previous[1]) / (now - self.previous[0])
            self.previous = now, cpu_s
        except (IndexError, OSError, ValueError):
            pass
        try:
            for row in (self.proc / "status").read_text().splitlines():
                if row.startswith("VmRSS:"):
                    metrics["rss_kib"] = int(row.split()[1])
                    break
        except (IndexError, OSError, ValueError):
            pass
        temperatures = []
        for zone in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
            try:
                temperatures.append(int(zone.read_text()) / 1000)
            except (OSError, ValueError):
                continue
        metrics["temp_c"] = max(temperatures, default=None)
        return metrics


def read_messages(stdout, messages):
    try:
        for line in stdout:
            received = time.monotonic_ns()
            try:
                data = json.loads(line)
            except (ValueError, UnicodeError):
                continue
            if isinstance(data, dict):
                messages.put((received, data))
    finally:
        messages.put(None)


class TelemetryEOF(Exception):
    pass


def next_message(messages, deadline):
    try:
        item = messages.get(timeout=max(0, deadline - time.monotonic()))
    except Empty:
        return None
    if item is None:
        raise TelemetryEOF
    return item


def send(process, ident, command, **fields):
    process.stdin.write(json.dumps(dict(id=ident, cmd=command, **fields)).encode() + b"\n")
    process.stdin.flush()


def frame_sample(received, data):
    if data.get("type") != "telemetry":
        return None
    camera, bpu = data.get("camera", {}), data.get("bpu", {})
    stamp = camera.get("frame_pts_ns")
    if type(stamp) is not int or not 0 < stamp <= received:
        return None
    return dict(mono_ns=received, frame_pts_ns=stamp, frame_id=camera.get("frame_id"),
                frame_age_ms=(received - stamp) / 1e6,
                power_mode=bpu.get("power_mode"), infer_ms=bpu.get("bpu_ms") if bpu.get("enabled") else None,
                infer_frames=bpu.get("infer_frames"), preview_drops=camera.get("preview_drops"),
                jpeg_frames=camera.get("jpeg_frames"))


def wait_for(messages, predicate, description):
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        item = next_message(messages, deadline)
        if item and predicate(*item):
            return item[1]
    raise RuntimeError(f"timed out waiting for {description}")


def phase(process, messages, ident, enabled, duration, eco_wait_s=5.0):
    send(process, ident, "set_eco_mode", enable=int(enabled))
    ack = wait_for(messages, lambda _, data: data.get("type") == "ack" and data.get("id") == ident,
                   "set_eco_mode acknowledgement")
    if not ack.get("ok"):
        raise RuntimeError(ack.get("error", "set_eco_mode rejected"))

    start = time.monotonic()
    samples = []
    if enabled:
        wait_deadline = start + eco_wait_s
        while (item := next_message(messages, wait_deadline)) is not None:
            received, data = item
            if received / 1e9 > wait_deadline:
                break
            sample = frame_sample(received, data)
            if sample and sample["power_mode"] == "eco_10hz":
                start = received / 1e9
                samples.append(sample)
                break
        if not samples:
            return dict(summarize([]), eco_verified=False, status="unverified_eco_mode")
    deadline = start + duration
    previous_frame = samples[0]["frame_pts_ns"] if samples else None
    previous_infer = samples[0]["infer_frames"] if samples else None
    next_system = start
    system = ProcessMetrics(process.pid)
    while time.monotonic() < deadline:
        item = next_message(messages, deadline)
        if item is None:
            break
        received, data = item
        if not start <= received / 1e9 <= deadline:
            continue
        sample = frame_sample(received, data)
        if not sample or (sample["frame_pts_ns"] == previous_frame and received - previous_frame <= FRESH_NS):
            continue
        previous_frame = sample["frame_pts_ns"]
        if sample["infer_frames"] is not None and sample["infer_frames"] == previous_infer:
            sample["infer_ms"] = None
        previous_infer = sample["infer_frames"]
        if received / 1e9 >= next_system:
            sampled_at = time.monotonic()
            sample.update(system.sample(sampled_at))
            next_system = sampled_at + SAMPLE_SYSTEM_S
        samples.append(sample)
    if not samples:
        raise RuntimeError("benchmark phase produced no frames with valid timestamps")
    summary = summarize(samples)
    if enabled:
        modes = summary.get("power_mode") or {}
        if (set(modes) == {"eco_10hz"} and summary["elapsed_s"] > 0
                and (summary["bpu_fps"] or 0) > 0 and (summary["jpeg_fps"] or 0) > 0):
            summary.update(eco_verified=True, status="ok")
        else:
            summary.update(eco_verified=False, status="unverified_eco_mode")
    return summary


def run(args):
    with tempfile.TemporaryDirectory(prefix="eco-pose-", dir=args.out) as directory:
        runtime, records = Path(directory) / "runtime", Path(directory) / "records"
        runtime.mkdir()
        records.mkdir()
        command = [str(args.bridge.resolve()), "--runtime-dir", str(runtime), "--record-dir", str(records)]
        if args.detector_mode:
            command.extend(("--detector-mode", args.detector_mode))
        if args.model:
            command.extend(("--model", str(args.model.resolve())))
        if args.no_bpu:
            command.append("--no-bpu")
        with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as process:
            messages = Queue()
            reader = threading.Thread(target=read_messages, args=(process.stdout, messages))
            reader.start()
            premature_eof = False
            try:
                wait_for(messages, lambda received, data: frame_sample(received, data)
                         and data["camera"].get("fresh") and received - data["camera"]["frame_pts_ns"] <= FRESH_NS,
                         "a fresh telemetry frame")
                phases = {"active_30hz": phase(process, messages, 1, False, args.phase_s),
                          "eco_10hz": phase(process, messages, 2, True, args.phase_s, args.eco_wait_s)}
            except TelemetryEOF:
                premature_eof = True
            finally:
                try:
                    if process.poll() is None:
                        send(process, 3, "quit")
                except OSError:
                    pass
                finally:
                    try:
                        process.stdin.close()
                    except OSError:
                        pass
                    try:
                        exit_code = process.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                        raise RuntimeError("media bridge did not exit after quit") from None
                    finally:
                        reader.join()
        if premature_eof:
            raise RuntimeError(f"media bridge closed its telemetry stream (exit code {exit_code})")
        if exit_code != 0:
            raise RuntimeError(f"media bridge exited with code {exit_code}")
    eco = phases["eco_10hz"]
    return dict(detector_mode=args.detector_mode or "pose", no_bpu=args.no_bpu,
                phase_s=args.phase_s, eco_wait_s=args.eco_wait_s, bridge_exit_code=exit_code,
                eco_verified=eco["eco_verified"], status=eco["status"], phases=phases)


def write_report(out, summary):
    rows = ["# X5 camera-only eco and pose benchmark", "", f"Bridge exit code {summary['bridge_exit_code']}.",
            f"`status` = `{summary['status']}`, `eco_verified` = `{json.dumps(summary['eco_verified'])}`.", ""]
    for name, phase_summary in summary["phases"].items():
        rows.extend((f"## {name}", "", "| Metric | Observed |", "| --- | --- |"))
        for metric, value in phase_summary.items():
            rows.append(f"| {metric} | {json.dumps(value, sort_keys=True)} |")
        rows.append("")
    (out / "REPORT.md").write_text("\n".join(rows), encoding="utf-8")
    (out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--bridge", type=Path, required=True)
    parser.add_argument("--phase-s", type=float, default=15.0)
    parser.add_argument("--eco-wait-s", type=float, default=5.0)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--detector-mode", choices=("pose", "detect"))
    parser.add_argument("--model", type=Path)
    parser.add_argument("--no-bpu", action="store_true")
    args = parser.parse_args(argv)
    if not math.isfinite(args.phase_s) or args.phase_s <= 0:
        parser.error("--phase-s must be finite and positive")
    if not math.isfinite(args.eco_wait_s) or args.eco_wait_s <= 0:
        parser.error("--eco-wait-s must be finite and positive")
    try:
        args.out.mkdir(parents=True, exist_ok=True)
        write_report(args.out, run(args))
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"bench_eco_and_pose: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
