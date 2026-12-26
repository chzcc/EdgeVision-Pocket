"""Independently compare the raw fixed-length P0 transactions with the timeline."""
import binascii
import csv
import json
from pathlib import Path
import struct
import sys


def audit(root):
    raw = (root / "serial.bin").read_bytes()
    with (root / "serial.csv").open(newline="") as stream:
        rows = list(csv.reader(stream))[1:]
    summary = json.loads((root / "serial-summary.json").read_text())
    if not rows or len(raw) != 66 * len(rows) or summary["elapsed_s"] < 60:
        raise ValueError("unpaired transactions or short time window")
    last = 0
    for n, row in enumerate(rows):
        seq, before, tx_end, rx_end, *feedback = map(int, row)
        tx, rx = raw[66*n:66*n+40], raw[66*n+40:66*n+66]
        if seq != n or not last <= before <= tx_end <= rx_end:
            raise ValueError(f"invalid chronology at {n}")
        last = rx_end
        for packet in (tx, rx):
            if binascii.crc_hqx(packet[:-2],0) != int.from_bytes(packet[-2:],"big"):
                raise ValueError(f"bad CRC at {n}")
        expected = bytearray(38)
        expected[0:2] = b"\xa9\x5b"
        for pos in (4,7,10):
            expected[pos] = 0x90
        if tx[:-2] != expected or rx[:2] != b"\xb5\x9a":
            raise ValueError(f"unexpected packet at {n}")
        values = [rx[2], rx[3], rx[4]&1, (rx[4]>>1)&7, rx[5], *struct.unpack("<9h",rx[6:24])]
        if values != feedback or values[1] or values[3] != 4 or values[4]&7 == 2:
            raise ValueError(f"feedback mismatch at {n}")
    if summary["requests"] != len(rows) or summary["valid_replies"] != len(rows):
        raise ValueError("counts disagree")
    print(f"PASS pairs={len(rows)} bytes={len(raw)} elapsed_s={summary['elapsed_s']:.6f} "
          "command=0 nonzero_requests=0 crc_errors=0")


if __name__ == "__main__":
    audit(Path(sys.argv[1]))
