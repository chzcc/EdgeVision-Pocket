"""Audit one P1-B capture without opening a device. Times use one monotonic clock."""

import argparse
from bisect import bisect_left, bisect_right
from binascii import crc_hqx
import csv
import json
from pathlib import Path
import re
import struct
import sys


SECOND = 1_000_000_000
LONG_GAP = 20_000_000
TX_HEADER = ["seq", "due_ns", "before_ns", "tx_end_ns", "expirations", "hex"]
RX_HEADER = ["seq", "rx_ns", "hex"]
SECONDS_HEADER = ["second", "start_ns", "end_ns", "tx_count", "rx_count", "tx_ge_50"]
GAPS_HEADER = [
    "prev_seq", "seq", "prev_tx_end_ns", "tx_end_ns", "gap_ns",
    "prev_due_ns", "due_ns", "before_ns", "lateness_ns", "write_ns",
    "expirations", "rx_during_gap", "next_tx_end_ns",
]


def expected_tx():
    # Two locked zero-rate axes, fixed third control byte, no external data.
    body = struct.pack("<2sBBBhBhBhB6h3I", b"\xa9\x5b", 0, 0, 0x90, 0,
                       0x90, 0, 0x08, 0, 0, *([0] * 9))
    return body + crc_hqx(body, 0).to_bytes(2, "big")


TX = expected_tx()


def distribution(samples):
    values = sorted(samples)
    n = len(values)
    result = {"count": n, "max": values[-1] if n else None}
    for p in (50, 95, 99):
        result[f"p{p}"] = values[(n * p + 99) // 100 - 1] if n else None
    return result


def angle_range(samples):
    return {"min": min(samples) if samples else None, "max": max(samples) if samples else None}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def records(path, header):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream, strict=True)
        require(next(reader, None) == header, f"{path.name}: unexpected header")
        for expected_seq, row in enumerate(reader):
            where = f"{path.name}:{reader.line_num}"
            require(len(row) == len(header), f"{where} column count")
            require(all(re.fullmatch("[0-9]+", s) for s in row[:-1]), f"{where} unsigned integer")
            numbers = tuple(map(int, row[:-1]))
            require(numbers[0] == expected_seq, f"{where} seq expected {expected_seq}")
            length = 80 if header == TX_HEADER else 52
            require(len(row[-1]) == length and re.fullmatch("[0-9a-f]+", row[-1]),
                    f"{where} invalid hex or length")
            packet = bytes.fromhex(row[-1])
            require(crc_hqx(packet[:-2], 0) == int.from_bytes(packet[-2:], "big"),
                    f"{where} invalid CRC")
            yield where, numbers, packet


def yaw_change(samples, times):
    """Shortest signed arc per adjacent pair, in hundredths of a degree."""
    if len(samples) < 2 or times[-1] <= times[0]:
        return None
    wraps = []
    change = 0
    max_step = 0
    for i in range(1, len(samples)):
        raw = samples[i] - samples[i-1]
        delta = (raw + 18000) % 36000 - 18000
        if delta != raw:
            wraps.append(i)
        change += delta
        max_step = max(max_step, abs(delta))
    elapsed = (times[-1]-times[0])/SECOND
    return dict(start_deg=samples[0]/100, end_deg=samples[-1]/100, span_s=elapsed,
                wrap_indices=wraps, max_step_deg=max_step/100, net_deg=change/100,
                mean_change_deg_s=change/100/elapsed)


def replay_stream(data):
    """Independently recover header/CRC-valid frames including overlap after truncation."""
    cursor = 0
    frames = []
    errors = 0
    while True:
        start = data.find(b"\xb5\x9a", cursor)
        if start < 0 or start + 26 > len(data):
            break
        candidate = data[start:start+26]
        if crc_hqx(candidate[:-2], 0) == int.from_bytes(candidate[-2:], "big"):
            frames.append(candidate)
            cursor = start + 26
        else:
            errors += 1
            cursor = start + 1
    return frames, errors


def analyze(root, report, seconds, gaps):
    run = json.loads((root / "run.json").read_text(encoding="utf-8-sig"))
    require(isinstance(run, dict), "run.json: expected object")
    for key in ("start_ns", "end_ns", "drain_ns", "duration_s"):
        require(type(run.get(key)) is int and run[key] >= 0, f"run.json: invalid {key}")
    start, end, drain, duration = (run[k] for k in ("start_ns", "end_ns", "drain_ns", "duration_s"))
    require(1 <= duration <= 600, "run.json: duration_s must be 1..600")
    require(start <= end <= drain, "run.json: invalid monotonic boundaries")
    require(run.get("mode") in ("pty", "x5"), "run.json: invalid mode")
    require(isinstance(run.get("status"), str), "run.json: invalid status")
    cutoff = start + duration * SECOND
    report.update(mode=run["mode"], status=run["status"], duration_s=duration,
                  start_ns=start, end_ns=end, drain_ns=drain, cutoff_ns=cutoff)
    errors = report["errors"]
    if run["status"] != "ok":
        errors.append("run status is not ok")
    if end < cutoff:
        errors.append("run ended before configured duration")

    tx = []
    for where, (_, due, before, done, exp), packet in records(root / "tx.csv", TX_HEADER):
        require(packet == TX, f"{where} unexpected command")
        require(start <= due <= before <= done <= end, f"{where} invalid TX times")
        require(exp > 0, f"{where} zero expirations")
        if tx:
            require(tx[-1][0] <= due and tx[-1][2] <= before, f"{where} TX time reversal")
        tx.append((due, before, done, exp))
    rx, yaw, motor, valid_packets = [], [], [], []
    for where, (_, timestamp), packet in records(root / "rx.csv", RX_HEADER):
        require(packet[:2] == b"\xb5\x9a", f"{where} invalid RX header")
        require(packet[3] == 0, f"{where} hardware error")
        require(packet[4] & 1, f"{where} expected upright mounting")
        require((packet[4] >> 1) & 7 == 4, f"{where} expected manual mode")
        require((rx[-1] if rx else start) <= timestamp <= drain, f"{where} invalid RX time")
        require(packet[5] & 7 != 2, f"{where} failed command status")
        if run["mode"] == "x5":
            require(packet[2] == 0x26, f"{where} unexpected firmware")
        valid_packets.append(packet)
        rx.append(timestamp)
        yaw.append(struct.unpack_from("<h", packet, 16)[0])
        motor.append(struct.unpack_from("<h", packet, 22)[0] / 100)

    binary = root / "rx.bin"
    if run["mode"] == "x5" or binary.exists():
        data = binary.read_bytes()
        recovered, crc_errors = replay_stream(data)
        report.update(rx_bytes=len(data), raw_crc_errors=crc_errors,
                      unparsed_bytes=len(data) - 26 * len(recovered))
        require(recovered == valid_packets, "rx.bin does not reproduce validated rx.csv")
    sent = [row[2] for row in tx]
    for second in range(duration):
        left = start + second * SECOND
        right = left + SECOND
        ntx = bisect_left(sent, right) - bisect_left(sent, left)
        nrx = bisect_left(rx, right) - bisect_left(rx, left)
        seconds.append((second, left, right, ntx, nrx, int(ntx >= 50)))
    low = [s[0] for s in seconds if s[3] < 50]
    if low:
        errors.append(f"TX below 50 in {len(low)} seconds")
    if not tx or not (999 * len(tx) <= 1000 * len(rx) <= 1000 * len(tx)):
        errors.append("RX/TX outside 99.9%..100% or no TX")
    for i in range(1, len(tx)):
        due, before, done, exp = tx[i]
        prev = sent[i-1]
        if done - prev > LONG_GAP:
            gaps.append((i-1, i, prev, done, done-prev, tx[i-1][0], due, before,
                         before-due, done-before, exp,
                         bisect_right(rx, done) - bisect_right(rx, prev),
                         sent[i+1] if i+1 < len(tx) else ""))
    report.update(
        tx_count=len(tx), rx_count=len(rx), rx_ratio=len(rx)/len(tx) if tx else None,
        tx_after_window=len(tx)-bisect_left(sent, cutoff),
        rx_after_window=len(rx)-bisect_left(rx, cutoff),
        min_tx_per_second=min(s[3] for s in seconds), low_seconds=low,
        long_gap_count=len(gaps), needs_gap_review=bool(gaps),
        tx_gap_ns=distribution(b-a for a, b in zip(sent, sent[1:])),
        rx_gap_ns=distribution(b-a for a, b in zip(rx, rx[1:])),
        lateness_ns=distribution(b-d for d, b, _, _ in tx),
        write_ns=distribution(t-b for _, b, t, _ in tx),
        yaw_deg=angle_range([v/100 for v in yaw]), motor_yaw_deg=angle_range(motor),
        attitude_yaw_change=yaw_change(yaw, rx),
        missed_ticks=sum(row[3]-1 for row in tx),
    )
    # This is a candidate for human review only, never a milestone verdict.
    if run["mode"] == "x5" and motor and max(abs(min(motor)), abs(max(motor))) > 3:
        errors.append("relative yaw exceeded the supervised hold bound")
    report["eligible_600s"] = not errors and not gaps and duration == 600 and run["mode"] == "x5"


def audit(root):
    report = {"errors": [], "eligible_600s": False, "needs_gap_review": None}
    seconds, gaps = [], []
    try:
        analyze(root, report, seconds, gaps)
    except (ValueError, csv.Error, OSError) as exc:
        report["errors"].append(str(exc))
    report["audit_ok"] = not report["errors"]
    for name, header, rows in (("seconds.csv", SECONDS_HEADER, seconds),
                               ("long-gaps.csv", GAPS_HEADER, gaps)):
        with (root / name).open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(header)
            writer.writerows(rows)
    (root / "uart-summary.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    args = parser.parse_args()
    try:
        result = audit(args.run_dir)
    except OSError as exc:
        print(str(exc), file=sys.stderr)
        return 2
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result["audit_ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
