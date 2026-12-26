"""Offline only. Validate the fixed, reviewed P0 yaw return and follow traces."""
import binascii
import csv
import json
from pathlib import Path
import struct
import sys


def decode(line):
    a, b, c, tx, rx = line.split()
    a, b, c = int(a), int(b), int(c)
    tx, rx = bytes.fromhex(tx), bytes.fromhex(rx)
    if not a <= b <= c or len(tx) != 40 or len(rx) != 26:
        raise ValueError("invalid lengths or time order")
    for packet in (tx, rx):
        if binascii.crc_hqx(packet[:-2], 0) != int.from_bytes(packet[-2:], "big"):
            raise ValueError("CRC mismatch")
    if rx[:4] != bytes.fromhex("b59a2600") or rx[4] & 15 != 9 or rx[5] & 7 == 2:
        raise ValueError("firmware, mount, manual mode or status mismatch")
    if tx[:10] != bytes.fromhex("a95b0000900000900000") or any(tx[11:-2]):
        raise ValueError("unexpected command, other axis or nonzero input")
    return a, b, c, tx, rx, struct.unpack("<9h", rx[6:24])


def audit(folder, follow):
    path = folder / ("center.log" if follow else "home.log")
    phase = "before"
    rows, raw, markers = [], bytearray(), {}
    flags = {"before": 0x98 if follow else 0x90, "settle": 8 if follow else 0x98, "static": 8}
    events = ["BEGIN_FOLLOW_ZERO", "BEGIN_STATIC", "END_STATIC"] if follow else ["BEGIN_HOME"]
    lines = path.read_text(encoding="utf-8").splitlines()
    for line in lines:
        if line.startswith(("BEGIN_", "END_")):
            name, when = line.split()
            if not events or events.pop(0) != name:
                raise ValueError("unexpected event")
            markers[name] = int(when)
            phase = {"BEGIN_STATIC": "static", "END_STATIC": "end"}.get(name, "settle")
        elif line[:1].isdigit():
            a, b, c, tx, rx, values = decode(line)
            if tx[10] != flags[phase] or (rows and rows[-1][3] > a):
                raise ValueError("unexpected yaw byte or non-monotonic time")
            raw.extend(tx + rx)
            rows.append((phase, a, b, c, tx[10], *values))
    if events or (follow and lines[-1] != "exit=0") or (not follow and lines[-1] != "exit=1"):
        raise ValueError("unexpected capture termination")
    summary = {"pairs": len(rows), "exit": int(lines[-1][5:]), "events_ns": markers}
    for name in ("before", "settle", "static") if follow else ("before", "settle"):
        group = [r for r in rows if r[0] == name]
        gaps = [(q[2]-p[2])/1e6 for p,q in zip(group,group[1:])]
        yaw = [r[-1]/100 for r in group]
        summary[name] = dict(count=len(group), start_deg=yaw[0], end_deg=yaw[-1],
                             min_deg=min(yaw), max_deg=max(yaw), max_gap_ms=max(gaps),
                             over_20ms=sum(g>20 for g in gaps))
    if follow:
        seconds = (markers["END_STATIC"]-markers["BEGIN_STATIC"])/1e9
        static = [r for r in rows if r[0] == "static"]
        if seconds < 60 or not markers["BEGIN_STATIC"] <= static[0][1] <= static[-1][3] <= markers["END_STATIC"]:
            raise ValueError("invalid static interval")
        summary["static_seconds"] = seconds
        summary["static"]["within_3_deg"] = all(abs(r[-1]) <= 300 for r in static)
    with (folder/"yaw.csv").open("w", newline="") as file:
        w = csv.writer(file)
        w.writerow("phase before_ns tx_end_ns rx_end_ns yaw_byte rate_pitch rate_roll rate_yaw cam_roll cam_pitch cam_yaw mtr_pitch mtr_roll mtr_yaw".split())
        w.writerows(rows)
    (folder/"transactions.bin").write_bytes(raw)
    (folder/"yaw-summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    print(summary)


if __name__ == "__main__":
    audit(Path(sys.argv[1]), follow=(Path(sys.argv[1])/"center.log").exists())
