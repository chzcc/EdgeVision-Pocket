"""Audit one P0 10-restart + 1000 frame trial, preserving original diagnostics."""
import csv
import json
from pathlib import Path
import statistics
import sys

FIELDS = "n frame_id source_raw rx_mono_ns width height stride vstride format planes y_bytes uv_bytes y_min y_max valid".split()


def extract(lines):
    return [dict(zip(FIELDS, map(int, line.split(",")[1:]), strict=True))
            for line in lines if line.startswith("P0,")]


def audit(folder):
    raw = (folder / "capture-raw.log").read_text(encoding="utf-8")
    restart, series = raw.split("BEGIN_SERIES\n")
    (folder / "restart.log").write_text(restart, encoding="utf-8")
    for i, block in enumerate(restart.split("RESTART ")[1:], 1):
        sample = extract(block.splitlines())
        if (int(block.splitlines()[0]) != i or len(sample) != 1 or not sample[0]["valid"]
                or "P0_COMPLETE" not in block or "restart_exit=0" not in block):
            raise ValueError(f"invalid restart {i}")
    if restart.count("RESTART ") != 10 or "P0_COMPLETE\nEND_SERIES" not in series:
        raise ValueError("incomplete session")
    rows = extract(series.splitlines())
    with (folder / "capture.csv").open("w", newline="") as out:
        w = csv.DictWriter(out, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    if len(rows) != 1000 or not raw.strip().endswith("exit=0") or "stop failed" in raw:
        raise ValueError("wrong count, stop failure or missing exit")
    bad = [i for i,r in enumerate(rows) if r["n"] != i or not r["valid"] or r["y_min"] >= r["y_max"]]
    gaps, backwards, rx = [], [], []
    for a,b in zip(rows,rows[1:]):
        step = b["frame_id"] - a["frame_id"]
        if step > 1:
            gaps.append([a["frame_id"]+1,b["frame_id"]-1])
        if step <= 0 or b["source_raw"] <= a["source_raw"] or b["rx_mono_ns"] <= a["rx_mono_ns"]:
            backwards.append(b["n"])
        rx.append((b["rx_mono_ns"]-a["rx_mono_ns"])/1e6)
    result = dict(frames=len(rows), restarts=10, invalid_indices=bad, nonmonotonic_indices=backwards,
                  missing_ranges_inclusive=gaps, missing=sum(b-a+1 for a,b in gaps),
                  host_rx_fps=len(rx)*1000/sum(rx), rx_median_ms=statistics.median(rx),
                  rx_p95_ms=sorted(rx)[(95*len(rx)+99)//100-1], rx_max_ms=max(rx), first=rows[0],last=rows[-1])
    (folder/"capture-summary.json").write_text(json.dumps(result,indent=2)+"\n")
    print({k:v for k,v in result.items() if k not in ("first","last")})
    if bad or backwards:
        raise ValueError("inspect frame anomalies")


if __name__ == "__main__":
    audit(Path(sys.argv[1]))
