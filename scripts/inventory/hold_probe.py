"""Legacy P0 locked-zero probe. Requires verified zero trigger levels on all axes."""
import argparse
import binascii
import csv
import json
from pathlib import Path
import struct
import subprocess
import time

# XF(A5) v1.0.4. The zero trigger bits below are safe only after a zero baseline.
BODY = bytes.fromhex("a95b 0000 900000 900000 900000") + bytes(25)
PACKET = BODY + binascii.crc_hqx(BODY, 0).to_bytes(2, "big")
PORT = "/dev/ttyS1"


def validate(reply):
    if len(reply) != 26 or reply[:2] != b"\xb5\x9a":
        raise ValueError("incomplete response or sync error")
    if binascii.crc_hqx(reply[:-2], 0) != int.from_bytes(reply[-2:], "big"):
        raise ValueError("CRC mismatch")
    if reply[3] or ((reply[4] >> 1) & 7) != 4 or (reply[5] & 7) == 2:
        raise ValueError("unexpected hardware, mode or command state")
    return (reply[2], reply[3], reply[4] & 1, (reply[4] >> 1) & 7, reply[5],
            *struct.unpack("<9h", reply[6:24]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stationary-uart1", action="store_true",
                        help="operator has confirmed UART1, stable manual hold and supervision")
    parser.add_argument("--previous-controls", choices=["90,90,90"],
                        help="confirmed last roll,pitch,yaw control bytes in hex")
    args = parser.parse_args()
    if not args.stationary_uart1:
        parser.error("offline by default; verify hardware first")
    if args.previous_controls != "90,90,90":
        parser.error("unknown/changed trigger states: refuse legacy locked-zero packet")
    if len(PACKET) != 40 or PACKET[2:13] != bytes.fromhex("0000 900000 900000 900000"):
        raise RuntimeError("invalid hold packet")
    if subprocess.run(["fuser", PORT]).returncode != 1:
        raise RuntimeError("device busy or ownership check unavailable")
    if "console=ttyS1" in Path("/proc/cmdline").read_text():
        raise RuntimeError("serial console")
    if subprocess.run(["systemctl", "is-active", "--quiet", "serial-getty@ttyS1"]).returncode != 3:
        raise RuntimeError("check serial-getty first")
    import serial
    period = 10_000_000
    rows = []
    with open("serial.bin", "xb") as raw, open("serial.csv", "x", newline="") as table:
        writer = csv.writer(table)
        writer.writerow("seq before_ns tx_end_ns rx_end_ns fw hw inv mode cmd rate_pitch rate_roll rate_yaw cam_roll cam_pitch cam_yaw mtr_pitch mtr_roll mtr_yaw".split())
        with serial.Serial(PORT, 115200, timeout=0.03, write_timeout=0.02, exclusive=True) as port:
            if port.in_waiting:
                raise RuntimeError("unexpected traffic")
            start = due = time.monotonic_ns()
            end = start + 60_000_000_000
            while due < end:
                delay = due - time.monotonic_ns()
                if delay > 0:
                    time.sleep(delay / 1e9)
                before = time.monotonic_ns()
                if before >= end:
                    break
                sent = port.write(PACKET)
                tx = time.monotonic_ns()
                reply = port.read(26)
                rx = time.monotonic_ns()
                raw.write(PACKET[:sent] + reply)
                if sent != 40:
                    raise RuntimeError("short write")
                fields = validate(reply)
                writer.writerow((len(rows), before, tx, rx, *fields))
                rows.append((tx, rx, fields))
                due += period
                if due < rx:
                    due += ((rx - due) // period + 1) * period
            time.sleep(max(0, (end - time.monotonic_ns()) / 1e9))
            elapsed = (time.monotonic_ns() - start) / 1e9
    gaps = [(b[0]-a[0])/1e6 for a,b in zip(rows, rows[1:])]
    summary = dict(elapsed_s=elapsed, requests=len(rows), valid_replies=len(rows),
                   fw_bytes=sorted(set(r[2][0] for r in rows)), modes=sorted(set(r[2][3] for r in rows)),
                   tx_gap_max_ms=max(gaps), tx_gap_over_20ms=sum(g>20 for g in gaps),
                   tx_hex=PACKET.hex(), command_code=0, nonzero_rates_sent=0)
    print(json.dumps(summary))
    Path("serial-summary.json").write_text(json.dumps(summary,indent=2)+"\n")


if __name__ == "__main__":
    main()
