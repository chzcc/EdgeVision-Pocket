"""Synthetic P1-C checks using an in-memory UART and clock."""

from argparse import Namespace
import binascii
import csv
import importlib.util
import io
from pathlib import Path
import struct
import unittest
from unittest.mock import Mock, patch


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "p1c" / "axis_probe.py"
SPEC = importlib.util.spec_from_file_location("p1c_axis_probe", SCRIPT)
probe = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(probe)
BENCH_SPEC = importlib.util.spec_from_file_location("p1c_bench", SCRIPT.with_name("bench.py"))
bench = importlib.util.module_from_spec(BENCH_SPEC)
BENCH_SPEC.loader.exec_module(bench)


def checksum(data):
    return binascii.crc_hqx(data, 0).to_bytes(2, "big")


def feedback(position, *, firmware=0x26, hw=0, mode_mount=0x19, status=0,
             roll=1, yaw=24, cam_yaw=999):
    body = bytes((0xB5, 0x9A, firmware, hw, mode_mount, status)) + bytes(6)
    body += struct.pack("<6h", roll, 100 - position, cam_yaw, position, 81, yaw)
    return body + checksum(body)


class Clock:
    def __init__(self):
        self.ns = 0
        self.skip_at_ns = None

    def now(self):
        return self.ns

    def sleep(self, seconds):
        self.ns += round(seconds * 1e9)
        if self.skip_at_ns is not None and self.ns >= self.skip_at_ns:
            self.ns += 15_000_000
            self.skip_at_ns = None


class Port:
    in_waiting = 0

    def __init__(self, clock):
        self.clock = clock
        self.writes = []
        self.replies = []
        self.rate = 0
        self.rate_offset = 8
        self.position = 100
        self.positive_step = 3
        self.negative_step = -3
        self.interrupt_on_motion = False
        self.interrupted = False
        self.timeout_on_motion = False
        self.late_on_motion = False
        self.feedback_changes = {}

    def write(self, packet):
        self.writes.append(packet)
        self.rate = struct.unpack_from("<h", packet, self.rate_offset)[0]
        return len(packet)

    def read(self, size):
        if self.rate > 0:
            self.position += self.positive_step
        elif self.rate < 0:
            self.position += self.negative_step
        if self.rate_offset == 11:
            # Drift independently of commanded movement, including during the first pair.
            cam_yaw = 5000 if 200 <= len(self.writes) < 310 else -5000
            reply = feedback(100, yaw=self.position, cam_yaw=cam_yaw)
        else:
            reply = feedback(self.position, **self.feedback_changes)
        if self.rate and self.interrupt_on_motion:
            self.interrupted = True
        if self.rate and self.timeout_on_motion:
            self.clock.ns += 30_000_000
            reply = reply[:4]
        elif self.rate and self.late_on_motion:
            self.clock.ns += 30_000_000
        else:
            self.clock.ns += 6_000_000
        self.replies.append(reply[:size])
        return self.replies[-1]

    def rates(self):
        return [struct.unpack_from("<h", packet, self.rate_offset)[0] for packet in self.writes]


class AxisProbeTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.port = Port(self.clock)
        self.raw = io.BytesIO()
        self.csv = io.StringIO()

    def capture(self, mode="pitch", yaw_control=0x08):
        if mode == "yaw":
            self.port.rate_offset = 11
        probe.capture(self.port, self.raw, self.csv, mode, yaw_control,
                      lambda: self.port.interrupted, now=self.clock.now, sleep=self.clock.sleep)
        return list(csv.DictReader(io.StringIO(self.csv.getvalue())))

    def assert_wire(self, yaw_control, *, yaw=False):
        for packet in self.port.writes:
            self.assertEqual(len(packet), 40)
            self.assertEqual(packet[:8], bytes.fromhex("a95b000090000090"))
            self.assertEqual(packet[10], yaw_control)
            self.assertEqual(packet[13:38], bytes(25))
            if yaw:
                self.assertEqual(packet[8:10], b"\x00\x00")
                self.assertIn(packet[11:13], (b"\x00\x00", b"\x1e\x00", b"\xe2\xff"))
            else:
                self.assertEqual(packet[11:13], b"\x00\x00")
            self.assertEqual(packet[38:], checksum(packet[:38]))
        self.assertEqual(self.port.rates()[-1], 0)
        self.assertEqual(self.raw.getvalue(), b"".join(
            tx + rx for tx, rx in zip(self.port.writes, self.port.replies, strict=True)))

    def test_pitch_schedule_and_unchanged_other_axes(self):
        rows = self.capture()
        phases = [("baseline", 0, 0, 200)]
        for cycle in range(1, 6):
            phases.extend((("positive", cycle, 30, 40), ("hold_pos", cycle, 0, 60),
                           ("negative", cycle, -30, 40), ("hold_neg", cycle, 0, 80)))
        phases.append(("final", 0, 0, 100))
        self.assertEqual(list(rows[0]), probe.HEADER)
        self.assertEqual([(r["phase"], int(r["cycle"]), int(r["pitch_cmd"])) for r in rows],
                         [(phase, cycle, rate) for phase, cycle, rate, n in phases for _ in range(n)])
        self.assertEqual(len(self.port.writes), 1401)
        self.assertEqual(self.clock.ns, 14_006_000_000)
        self.assertEqual(self.port.writes[0].hex(),
                         "a95b000090000090000008000000000000000000000000000000000000000000000000000000ee47")
        self.assertEqual({r["mtr_yaw"] for r in rows}, {"24"})
        self.assertEqual({r["mtr_roll"] for r in rows}, {"81"})
        self.assert_wire(0x08)

    def test_static_fresh_profile_skips_missed_tick(self):
        self.clock.skip_at_ns = 100_000_000
        rows = self.capture("static", yaw_control=0x00)
        timestamps = [int(row["tx_ns"]) for row in rows]
        self.assertEqual(timestamps[9:13], [90_000_000, 115_000_000, 130_000_000, 140_000_000])
        self.assertEqual(len(rows), 1998)
        self.assertEqual(self.clock.ns, 20_006_000_000)
        self.assertEqual(set(self.port.rates()), {0})
        self.assert_wire(0x00)

    def test_cancellation_preempts_next_motion_write(self):
        self.port.interrupt_on_motion = True
        with self.assertRaisesRegex(probe.ProbeAbort, "interrupted"):
            self.capture()
        self.assertEqual(self.port.rates()[-3:], [0, 30, 0])
        self.assertEqual(self.port.rates().count(30), 1)
        self.assert_wire(0x08)

    def test_partial_feedback_timeout_is_preserved_and_revokes(self):
        self.port.timeout_on_motion = True
        with self.assertRaisesRegex(probe.ProbeAbort, "feedback timeout"):
            self.capture()
        self.assertEqual(self.port.rates()[-3:], [0, 30, 0])
        self.assertEqual(len(self.port.replies[-2]), 4)
        self.assert_wire(0x08)

    def test_complete_feedback_at_deadline_also_revokes(self):
        self.port.late_on_motion = True
        with self.assertRaisesRegex(probe.ProbeAbort, "feedback timeout"):
            self.capture()
        self.assertEqual(self.port.rates()[-3:], [0, 30, 0])
        self.assert_wire(0x08)

    def test_unmeasurable_first_pulse_prevents_negative_motion(self):
        self.port.positive_step = 0
        with self.assertRaisesRegex(probe.ProbeAbort, "no measurable pitch response"):
            self.capture()
        self.assertEqual(self.port.rates().count(30), 40)
        self.assertNotIn(-30, self.port.rates())
        self.assert_wire(0x08)

    def test_first_pair_must_return_before_second_cycle(self):
        self.port.negative_step = -2
        with self.assertRaisesRegex(probe.ProbeAbort, "did not return"):
            self.capture()
        self.assertEqual(self.port.rates().count(30), 40)
        self.assertEqual(self.port.rates().count(-30), 40)
        self.assert_wire(0x08)

    def test_excursion_limit_revokes_a_pulse(self):
        self.port.positive_step = 251
        with self.assertRaisesRegex(probe.ProbeAbort, "pitch excursion"):
            self.capture()
        self.assertEqual(self.port.rates()[-3:], [0, 30, 0])
        self.assert_wire(0x08)

    def test_reply_status_crc_and_initial_limits(self):
        bad = {"firmware": 0x25, "hw": 1, "mode_mount": 0x18, "status": 2}
        for key, value in bad.items():
            with self.subTest(key=key), self.assertRaises(probe.ProbeAbort):
                probe.decode(feedback(100, **{key: value}))
        with self.assertRaisesRegex(probe.ProbeAbort, "CRC"):
            probe.decode(feedback(100)[:-2] + b"\x00\x00")
        for reply in (feedback(500), feedback(100, roll=501), feedback(100, yaw=300)):
            with self.subTest(reply=reply), self.assertRaises(probe.ProbeAbort):
                probe.check_angles(probe.decode(reply), None)

    def test_yaw_schedule_wire_and_camera_drift(self):
        rows = self.capture("yaw", yaw_control=0x00)
        self.assertEqual(list(rows[0]), [*probe.HEADER, "yaw_cmd"])
        expected = [0] * 200 + ([30] * 40 + [0] * 60 + [-30] * 40 + [0] * 80) * 5 + [0] * 100
        self.assertEqual([int(row["yaw_cmd"]) for row in rows], expected)
        self.assertEqual(self.port.rates(), expected + [0])
        self.assertEqual({row["pitch_cmd"] for row in rows}, {"0"})
        self.assertEqual({row["cam_yaw"] for row in rows}, {"-5000", "5000"})
        self.assertEqual(self.clock.ns, 14_006_000_000)
        self.assert_wire(0x00, yaw=True)

    def test_yaw_first_pair_and_excursion_failures_hold(self):
        cases = (
            ("no measurable yaw response", 100, 0, -3, 40, 0),
            ("no measurable opposing yaw response", 100, 3, 0, 40, 40),
            ("no measurable opposing yaw response", 0, 3, 1, 40, 40),
            ("did not return", 100, 3, -2, 40, 40),
            ("yaw excursion", -24, 301, -3, 1, 0),
        )
        for message, initial, step, reverse, pos_count, neg_count in cases:
            with self.subTest(message=message, reverse=reverse):
                self.setUp()
                self.port.position = initial
                self.port.positive_step = step
                self.port.negative_step = reverse
                with self.assertRaisesRegex(probe.ProbeAbort, message):
                    self.capture("yaw")
                self.assertEqual(self.port.rates().count(30), pos_count)
                self.assertEqual(self.port.rates().count(-30), neg_count)
                self.assert_wire(0x08, yaw=True)

    def test_yaw_excursion_boundary_uses_motor_feedback(self):
        initial = probe.decode(feedback(100, yaw=-150, cam_yaw=-5000))
        probe.check_angles(probe.decode(feedback(100, yaw=150, cam_yaw=5000)), initial, "yaw")
        with self.assertRaisesRegex(probe.ProbeAbort, "yaw excursion"):
            probe.check_angles(probe.decode(feedback(100, yaw=151, cam_yaw=-5000)), initial, "yaw")

    def test_yaw_interrupt_and_timeout_hold(self):
        for failure, message in (("interrupt_on_motion", "interrupted"),
                                 ("timeout_on_motion", "feedback timeout"),
                                 ("late_on_motion", "feedback timeout")):
            with self.subTest(failure=failure):
                self.setUp()
                setattr(self.port, failure, True)
                with self.assertRaisesRegex(probe.ProbeAbort, message):
                    self.capture("yaw")
                self.assertEqual(self.port.rates()[-3:], [0, 30, 0])
                self.assert_wire(0x08, yaw=True)

    def test_cli_rejects_unconfirmed_or_unsupervised_access(self):
        cases = ([], ["--mode", "static"], ["--mode", "static", "--confirmed-909"],
                 ["--mode", "pitch", "--confirmed-909008"],
                 ["--mode", "static", "--confirmed-909008", "--confirmed-fresh-909000"])
        for argv in cases:
            with self.subTest(argv=argv), patch("sys.stderr", io.StringIO()), \
                    patch.object(probe, "check_uart_owner") as uart, self.assertRaises(SystemExit) as exc:
                probe.main(argv)
            self.assertEqual(exc.exception.code, 2)
            uart.assert_not_called()

    def test_yaw_cli_rejects_missing_or_wrong_supervision_before_uart_checks(self):
        cases = (
            ("yaw", [], "yaw requires --supervised-yaw"),
            ("static", ["--supervised-yaw"], "--supervised-yaw requires yaw mode"),
            ("pitch", ["--supervised-pitch", "--supervised-yaw"], "--supervised-yaw requires yaw mode"),
            ("yaw", ["--supervised-pitch", "--supervised-yaw"], "--supervised-pitch requires pitch mode"),
        )
        for module, check in ((probe, "check_uart_owner"), (bench, "check_uart")):
            for mode, flags, message in cases:
                with self.subTest(module=module.__name__, mode=mode, flags=flags), \
                        patch("sys.stderr", io.StringIO()) as err, patch.object(module, check) as uart, \
                        self.assertRaises(SystemExit) as exc:
                    module.main(["--mode", mode, "--confirmed-909008", *flags])
                self.assertEqual(exc.exception.code, 2)
                self.assertIn(message, err.getvalue())
                uart.assert_not_called()

    def test_bench_forwards_yaw_mode_and_supervision(self):
        args = Namespace(mode="yaw", confirmed_909008=True, supervised_pitch=False, supervised_yaw=True)
        camera = Mock(poll=Mock(side_effect=[None, 0, 0]))
        serial = Mock(poll=Mock(return_value=0))
        with patch.object(bench, "start_logged", side_effect=[camera, serial]) as start, \
                patch.object(bench, "wait_for_ready"), patch.object(bench, "check_uart_idle"), \
                patch.object(Path, "read_bytes", return_value=b"P1C_COMPLETE\n"):
            bench.run_capture(args, Path("scene_probe"))
        self.assertEqual(start.call_args_list[0].args[2]["P1C_SECONDS"], "19")
        start.assert_called_with(
            [bench.sys.executable, "-B", str(SCRIPT), "--mode", "yaw", "--confirmed-909008",
             "--supervised-yaw"], "serial.log")


if __name__ == "__main__":
    unittest.main()
