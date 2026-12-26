"""Synthetic P1-B boundary checks, with no external device or production logs."""

import binascii
import csv
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import io

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "uart_stats" / "audit.py"
SPEC = importlib.util.spec_from_file_location("pocket_uart_audit", SCRIPT)
audit = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(audit)
TX = "a95b000090000090000008000000000000000000000000000000000000000000000000000000ee47"
START = 5_000_000_000
MS = 1_000_000


def packet(**changes):
    """Construct RX bytes independently of the decoder using known field offsets."""
    payload = bytearray(24)
    payload[:6] = bytes.fromhex("b59a26001900")
    payload[16:18] = (-877).to_bytes(2, "little", signed=True)
    payload[22:24] = (193).to_bytes(2, "little", signed=True)
    for key, value in changes.items():
        payload[int(key)] = value
    return payload.hex() + binascii.crc_hqx(payload, 0).to_bytes(2, "big").hex()


RX = packet()


class AuditTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def make(self, duration=1, hz=50, mode="pty", rx_delta=0, extra_tx=0):
        end = START + duration * 1000 * MS
        self.run_meta = dict(start_ns=START, end_ns=end, drain_ns=end+10*MS,
                             duration_s=duration, mode=mode, status="ok")
        self.tx, self.rx = [], []
        for i in range(duration * hz + extra_tx):
            t = START + i * 1000 * MS // hz
            self.tx.append([i, t, t, t, 1, TX])
        for i in range(len(self.tx)+rx_delta):
            self.rx.append([i, self.tx[min(i, len(self.tx)-1)][3]+MS, RX])

    def execute(self, expected=0, raw=None):
        if raw is not None or self.run_meta["mode"] == "x5":
            if raw is None:
                raw = b"".join(bytes.fromhex(row[2]) for row in self.rx)
            (self.root/"rx.bin").write_bytes(raw)
        (self.root / "run.json").write_text(json.dumps(self.run_meta), encoding="utf-8")
        for name, header, rows in (("tx", audit.TX_HEADER, self.tx), ("rx", audit.RX_HEADER, self.rx)):
            with (self.root / f"{name}.csv").open("w", newline="", encoding="utf-8") as stream:
                csv.writer(stream).writerows([header, *rows])
        with patch("sys.argv", [str(SCRIPT), str(self.root)]), patch("sys.stdout", io.StringIO()):
            code = audit.main()
        result = json.loads((self.root / "uart-summary.json").read_text(encoding="utf-8"))
        self.assertEqual(code, expected, result)
        self.assertEqual(not result["errors"], expected == 0)
        if expected:
            self.assertFalse(result["eligible_600s"])
        return result

    def test_yaw_wrap_both_directions(self):
        for sign in [-1, 1]:
            samples = [sign*v for v in (17997, 17999, -17999, -17998)]
            result = audit.yaw_change(samples, [0, 10*MS, 20*MS, 30*MS])
            self.assertEqual(result["net_deg"], sign*0.05)
            self.assertEqual(result["wrap_indices"], [2])
            self.assertEqual(result["max_step_deg"], .02)
        self.assertIsNone(audit.yaw_change([0], [10]))

    def test_raw_crc_and_truncated_overlap(self):
        self.make(mode="x5")
        reply = bytes.fromhex(RX)
        corrupt = reply[:-1]+bytes([reply[-1]^1])
        raw = b"garbage"+corrupt+reply[:12]+reply*len(self.rx)
        report = self.execute(raw=raw)
        self.assertEqual(report["raw_crc_errors"], 2)
        self.assertEqual(report["unparsed_bytes"], 7+26+12)
        self.assertIn("rx.bin", self.execute(1, raw=raw[:-1])["errors"][0])

    def test_exact_boundaries_and_drain(self):
        self.assertEqual(audit.TX.hex(), TX)
        self.make(duration=2, mode="x5", extra_tx=1)
        result = self.execute()
        self.assertFalse(result["eligible_600s"])
        self.assertEqual(result["min_tx_per_second"], 50)
        self.assertEqual(result["tx_count"], 101)
        self.assertEqual(result["rx_count"], 101)
        self.assertEqual(result["rx_after_window"], 1)
        self.assertEqual(result["tx_after_window"], 1)
        self.assertEqual(result["long_gap_count"], 0)
        self.assertEqual(result["yaw_deg"], {"min": -8.77, "max": -8.77})
        self.assertEqual(result["motor_yaw_deg"]["max"], 1.93)
        with (self.root / "seconds.csv").open(encoding="utf-8") as f:
            self.assertEqual([r["tx_count"] for r in csv.DictReader(f)], ["50", "50"])

    def test_percentile_and_long_gap_context(self):
        self.assertEqual(audit.distribution(range(1, 21)), {
            "count": 20, "p50": 10, "p95": 19, "p99": 20, "max": 20,
        })
        self.make(hz=100)
        self.tx[4][1:4] = [START+51*MS, START+52*MS, START+53*MS]
        self.tx[4][4] = 2
        self.tx[5][1:4] = [START+54*MS]*3
        result = self.execute()
        self.assertTrue(result["needs_gap_review"])
        self.assertEqual(result["long_gap_count"], 1)
        self.assertEqual(result["missed_ticks"], 1)
        with (self.root / "long-gaps.csv").open(encoding="utf-8") as f:
            row, = csv.DictReader(f)
            self.assertEqual(row["seq"], "4")
            self.assertEqual(int(row["gap_ns"]), 23*MS)
            self.assertEqual(int(row["write_ns"]), MS)

    def test_ratio_and_full_seconds(self):
        self.make(duration=10, hz=100, rx_delta=-1)
        self.assertEqual(self.execute()["rx_ratio"], 0.999)
        self.rx.pop()
        self.assertLess(self.execute(1)["rx_ratio"], 0.999)
        self.make(rx_delta=1)
        self.assertGreater(self.execute(1)["rx_ratio"], 1)
        self.make(hz=49)
        self.assertEqual(self.execute(1)["low_seconds"], [0])
        self.make(hz=0)
        self.assertIsNone(self.execute(1)["rx_ratio"])

    def test_fail_closed_on_bad_input(self):
        for name, col, value in [
            ("rx", 0, 99), ("tx", 0, 99), ("rx", 1, START-1), ("tx", 4, 0),
            ("rx", 2, RX[:-2]+"ff" if RX[-2:]!="ff" else RX[:-2]+"00"),
            ("rx", 2, RX.upper()), ("rx", 2, packet(**{"3":1})),
            ("rx", 2, packet(**{"5":2})), ("rx", 2, packet(**{"4":0x18})), ("rx", 2, packet(**{"4":0x17})),
            ("rx", 2, packet(**{"0":0})), ("tx", 5, TX[:-2]),
            ("tx", 5, "00"*40),
        ]:
            with self.subTest(name=name, column=col):
                self.make()
                getattr(self, name)[2][col] = value
                self.execute(1)
        self.make()
        self.run_meta["status"] = "stopped"
        self.run_meta["end_ns"] -= 1
        self.assertEqual(len(self.execute(1)["errors"]), 2)

    def test_only_full_x5_capture_can_qualify(self):
        self.make(duration=600)
        self.assertFalse(self.execute()["eligible_600s"])
        self.run_meta["mode"] = "x5"
        self.assertTrue(self.execute()["eligible_600s"])


if __name__ == "__main__":
    unittest.main()
