from collections import deque
import struct
import threading
import unittest
from unittest.mock import Mock, patch

from web.gimbal_controller import (FEEDBACK_NS, FOLLOW_BRIDGE_HOLD_NS, Feedback, crc16,
                                   decode_feedback, GimbalController, PERIOD_NS, PITCH_LIMIT,
                                   SerialPort, YAW_LIMIT, request_frame)


class FeedbackDecodeTests(unittest.TestCase):
    def test_camera_gyro_fields_use_protocol_order_and_deci_degrees_per_second(self):
        header = b"\xb5\x9a\x26\x00\x19\x00"
        body = header + struct.pack("<9h", -32, 27, 111, 200, -301, 9000, 600, 0, -800)
        feedback = decode_feedback(body + crc16(body))
        self.assertEqual((feedback.gyro_pitch_dps, feedback.gyro_roll_dps, feedback.gyro_yaw_dps),
                         (-3.2, 2.7, 11.1))
        self.assertEqual((feedback.cam_yaw, feedback.mtr_pitch, feedback.mtr_yaw), (90.0, 6.0, -8.0))
        self.assertTrue(feedback.safe)


class SimulatedXfPort:
    """Advance one 10 ms step using the C-20T yaw control byte and rate payload."""

    def __init__(self):
        self.yaw_cdeg = 0
        self.packet = None

    def write(self, packet):
        self.packet = packet
        if packet[10] == 0x00:
            self.yaw_cdeg -= max(-10, min(10, self.yaw_cdeg))
        else:
            self.yaw_cdeg += struct.unpack_from("<h", packet, 11)[0] // 10

    def read(self):
        return Feedback(mtr_yaw=self.yaw_cdeg / 100)


class FollowPersistenceTest(unittest.TestCase):
    def setUp(self):
        self.now = 1_000_000_000
        self.ready = True
        self.plan = (0.0, 0.0)
        self.port = SimulatedXfPort()
        self.controller = GimbalController(self.port, clock=lambda: self.now, live_ready=lambda: self.ready,
                                           follow_plan=lambda now, feedback: self.plan)
        self.controller.tick()
        self.controller.arm(True)
        self.epoch = self.controller.epoch
        self.now += 1
        self.controller.follow(True, epoch=self.epoch, sequence=1)

    def assert_packet(self, ctrl_hex):
        self.assertEqual(" ".join(f"{self.port.packet[i]:02x}" for i in (4, 7, 10)), ctrl_hex)
        self.assertEqual(self.port.packet, request_frame(lock_yaw=ctrl_hex == "90 90 90"))
        self.assertEqual((self.controller.output, self.controller.ctrl_hex), ((0.0, 0.0), ctrl_hex))

    def test_zero_rate_wire_control_and_payload(self):
        for lock_yaw, expected in ((False, 0x00), (True, 0x90)):
            packet = request_frame(0.0, 0.0, lock_yaw=lock_yaw)
            self.assertEqual(struct.unpack_from("<BhBhBh", packet, 4), (0x90, 0, 0x90, 0, expected, 0))

    def test_each_follow_soft_limit_zeros_both_shaped_axes_on_the_wire(self):
        for feedback, plan in ((Feedback(mtr_yaw=YAW_LIMIT), (6, 6)),
                               (Feedback(mtr_yaw=-YAW_LIMIT), (-6, 6)),
                               (Feedback(mtr_pitch=-PITCH_LIMIT), (6, 6)),
                               (Feedback(mtr_pitch=PITCH_LIMIT), (6, -6)),
                               (Feedback(mtr_yaw=YAW_LIMIT, mtr_pitch=PITCH_LIMIT), (6, -6))):
            with self.subTest(feedback=feedback):
                self.setUp()
                self.plan = plan
                self.controller.follow_slew = True
                for _ in range(5):
                    self.now += PERIOD_NS
                    self.controller.tick()
                self.assertTrue(all(self.controller.output))
                self.controller.feedback = feedback
                self.now += PERIOD_NS
                self.controller.tick()
                self.assert_packet("90 90 90")
                self.assertTrue(self.controller.snapshot()["boundary_hold"])
                self.assertEqual(self.controller.epoch, self.epoch)
                self.plan = tuple(-rate for rate in plan)
                self.controller.feedback = feedback
                self.now += PERIOD_NS
                self.controller.tick()
                self.assertEqual(self.controller.output, tuple(0.3 if rate > 0 else -0.3 for rate in self.plan))

    def test_uart_tick_reports_stage_timestamps_and_rolling_lateness(self):
        for delay_ms in range(1, 21):
            self.now += PERIOD_NS
            self.controller.tick(scheduled_ns=self.now - delay_ms * 1_000_000)
        snapshot = self.controller.snapshot()
        self.assertEqual(snapshot["scheduled_tick_ns"], self.now - 20_000_000)
        for name in ("worker_wakeup_ns", "decision_ns", "write_begin_ns", "write_end_ns", "feedback_received_ns"):
            self.assertEqual(snapshot[name], self.now)
        self.assertEqual([snapshot[key] for key in ("lateness_p50_ms", "lateness_p95_ms",
                                                    "lateness_p99_ms", "lateness_max_ms")], [10, 19, 20, 20])

    def test_serial_port_only_writes_observe_when_unexpected_bytes_are_pending(self):
        port = SerialPort.__new__(SerialPort)
        port.fd = 17
        observe = request_frame()
        with patch("web.gimbal_controller.select.select", return_value=([port.fd], [], [])), \
                patch("web.gimbal_controller.os.read", return_value=b"unexpected"), \
                patch("web.gimbal_controller.os.write", return_value=len(observe)) as write:
            with self.assertRaisesRegex(OSError, "unexpected UART bytes before request"):
                port.write(request_frame(lock_yaw=True))
            write.assert_not_called()
            with self.assertRaisesRegex(OSError, "unexpected UART bytes before hold"):
                port.write(observe)
            write.assert_called_once_with(port.fd, observe)

    def test_serial_feedback_accumulates_fragments_without_waiting(self):
        port = SerialPort.__new__(SerialPort)
        port.fd = 17
        port._rx = bytearray()
        port._requests = deque([self.now])
        packet = bytes.fromhex("b5 9a 26 00 09 00") + bytes(18)
        packet += crc16(packet)
        with patch("web.gimbal_controller.time.perf_counter_ns", return_value=self.now + PERIOD_NS), \
                patch("web.gimbal_controller.os.read", side_effect=[packet[:8], BlockingIOError(), packet[8:]]) as read:
            self.assertIsNone(port.read())
            self.assertIsNone(port.read())
            self.assertEqual(port.read(), Feedback())
        self.assertEqual([call.args[1] for call in read.call_args_list], [26, 18, 18])
        self.assertEqual(port.last_report_ns, self.now)

    def test_worker_keeps_absolute_phase_and_skips_overdue_ticks(self):
        origin = self.now
        self.plan = (4, -2)
        periods = []
        writes = []
        delays = iter((0, 2, 23, 0))
        send = self.port.write

        def write(packet):
            writes.append((self.now - origin, packet))
            send(packet)

        def wait(timeout):
            periods.append(round(timeout * 1e9))
            delay = next(delays, None)
            if delay is None:
                self.controller.stopping.set()
            else:
                self.now += periods[-1] + delay * 1_000_000
            return False

        with patch.object(self.port, "write", side_effect=write), patch.object(self.controller.wake, "wait", wait):
            self.controller._run()
        self.assertEqual(periods, [0, 10_000_000, 8_000_000, 7_000_000, 10_000_000])
        self.assertEqual([offset for offset, _ in writes[:-1]], [0, 12_000_000, 43_000_000, 50_000_000])
        self.assertEqual(writes[1][1], request_frame(4, -2, lock_yaw=True))
        self.assertEqual(writes[2][1], request_frame())
        self.assertEqual(self.controller.snapshot()["skipped_ticks"], 2)

    def test_jerk_shape_clears_on_soft_limit_and_missed_deadline(self):
        self.plan = (6, 6)
        self.controller.enable_jerk_limit = True
        for step in range(1, 6):
            self.now += PERIOD_NS
            self.controller.tick()
            for accel in self.controller._shaped_accel:
                self.assertAlmostEqual(accel, step * 3.6, places=6)
        self.assertTrue(all(self.controller.output))
        self.controller.feedback = Feedback(mtr_yaw=YAW_LIMIT)
        self.now += PERIOD_NS
        self.controller.tick()
        self.assert_packet("90 90 90")
        self.assertEqual(self.controller._shaped_accel, (0, 0))
        self.now += PERIOD_NS
        self.controller.tick(scheduled_ns=self.now - PERIOD_NS, periodic=True)
        self.assert_packet("90 90 90")
        self.assertEqual(self.controller._shaped_velocity, (0, 0))
        self.assertEqual(self.controller._shaped_accel, (0, 0))

    def test_pre_write_rechecks_clock_after_readiness(self):
        for jump in (FEEDBACK_NS, -PERIOD_NS):
            with self.subTest(jump=jump):
                self.setUp()
                self.plan = (4, -2)
                self.now += PERIOD_NS
                planned = self.now
                callbacks = 0

                def ready():
                    nonlocal callbacks
                    callbacks += 1
                    if callbacks == 2:
                        self.now = planned + jump
                    return True

                self.controller.live_ready = ready
                self.controller.tick()
                self.assertEqual(self.controller.state, "OBSERVE")
                self.assert_packet("90 90 00")

    def test_tick_revokes_if_clock_moves_backwards(self):
        self.now = self.controller.last_tick - 1
        self.plan = (4, -2)
        self.controller.tick()
        self.assertEqual(self.controller.state, "OBSERVE")
        self.assert_packet("90 90 00")

    def test_follow_holds_yaw_through_6000_ticks_and_transient_delays(self):
        held_at_25 = stale_ticks = 0
        for step in range(1, 6001):
            self.now += PERIOD_NS
            phase = step % 1000
            target = 2400 if 500 <= phase < 530 else 2500
            self.ready = not 505 <= phase < 525
            self.plan = (max(-10, min(10, (target - self.port.yaw_cdeg))), 0.0)
            if step % 10 == 0 and not 400 <= phase < 430:
                self.controller.follow(True, epoch=self.epoch, sequence=step)
            before = self.port.yaw_cdeg
            self.controller.tick()
            self.assertEqual((self.controller.state, self.controller.epoch), ("FOLLOW", self.epoch))
            if not self.ready:
                self.assert_packet("90 90 90")
                self.assertEqual(self.port.yaw_cdeg, before)
                stale_ticks += 1
            elif target == before == 2500:
                self.assert_packet("90 90 90")
                self.assertEqual(self.port.yaw_cdeg, 2500)
                held_at_25 += 1
        self.assertEqual(stale_ticks, 120)
        self.assertGreater(held_at_25, 5000)

    def test_follow_bridge_grace_ends_at_300_ms(self):
        self.plan = (4.0, 0.0)
        self.ready = False
        for _ in range(FOLLOW_BRIDGE_HOLD_NS // PERIOD_NS):
            self.now += PERIOD_NS
            self.controller.tick()
            self.assert_packet("90 90 90")
        self.now += PERIOD_NS
        self.controller.tick()
        self.assertEqual((self.controller.state, self.controller.reason), ("OBSERVE", "bridge frame stale"))
        self.assert_packet("90 90 00")

    def test_stale_or_unsafe_uart_bypasses_bridge_grace(self):
        for reason in ("UART feedback stale", "unsafe UART feedback"):
            with self.subTest(reason=reason):
                self.ready = False
                self.now += PERIOD_NS
                if reason == "UART feedback stale":
                    self.controller.feedback_ns = self.now - FEEDBACK_NS
                else:
                    self.controller.feedback = Feedback(hw_err=1)
                self.controller.tick()
                self.assertEqual((self.controller.state, self.controller.reason), ("OBSERVE", reason))
                self.assert_packet("90 90 00")
                self.ready = True
                self.controller.arm(True)
                self.now += 1
                self.controller.follow(True, epoch=self.controller.epoch, sequence=1)

    def test_active_hold_write_error_uses_observe_packet(self):
        port = Mock(wraps=self.port)
        port.write.side_effect = [OSError("UART write failed"), None]
        self.controller.port = port
        self.now += PERIOD_NS
        self.controller.tick()
        self.assertEqual([call.args[0] for call in port.write.call_args_list],
                         [request_frame(lock_yaw=True), request_frame()])
        self.assertEqual((self.controller.state, self.controller.output, self.controller.ctrl_hex),
                         ("OBSERVE", (0.0, 0.0), "90 90 00"))

    def test_disarm_estop_and_quiesce_use_observe_packet(self):
        for stop in (lambda: self.controller.disarm(), lambda: self.controller.disarm("emergency stop"),
                     lambda: self.controller.quiesce()):
            stop()
            self.now += PERIOD_NS
            self.controller.tick()
            self.assertEqual(self.controller.state, "OBSERVE")
            self.assert_packet("90 90 00")

    def test_serial_port_revalidates_after_select_before_os_write(self):
        from unittest.mock import Mock, patch
        from web.server import Studio, servo_telemetry

        for ms, expect_state, expect_yaw, expect_ctrl in (
            (1150, "FOLLOW", 3, "90 90 90"),
            (1151, "FOLLOW", 0, "90 90 90"),
            (1170, "OBSERVE", 0, "90 90 00"),
            (1139, "OBSERVE", 0, "90 90 00"),
        ):
            with self.subTest(now_ms=ms):
                port = SerialPort.__new__(SerialPort)
                port.fd = 17
                port.read = Feedback
                bridge = Mock(condition=threading.Condition())
                bridge.latest = dict(
                    camera=dict(fresh=True, frame_pts_ns=1_000_000_000),
                    tracking_state="locked",
                    subject_id=7,
                    subject_epoch=2,
                    tracks=[dict(track_id=7)],
                    framing=dict(anchor=[0.4, 0.3]),
                    servo=servo_telemetry("active", yaw_rate=4),
                )
                studio = Studio(bridge=bridge, port=port, start_worker=False)
                studio._set_subject_binding(7, 2)
                ctrl = studio.gimbal
                ctrl.enable_jerk_limit = False  # Exercise the write guard with a nonzero first command.
                now_val = [1_140_000_000]
                ctrl.clock = lambda: now_val[0]
                ctrl.feedback, ctrl.feedback_ns = Feedback(), now_val[0]
                ctrl.arm(True)
                now_val[0] += 1
                ctrl.follow(True, epoch=ctrl.epoch, sequence=1)
                now_val[0] = 1_150_000_000

                def pause(*_args):
                    now_val[0] = ms * 1_000_000
                    return [], [], []

                with patch("select.select", pause), patch("os.write", return_value=40) as writer:
                    ctrl.tick()
                yaw_ddeg = struct.unpack_from("<h", writer.call_args.args[1], 11)[0]
                self.assertEqual((ctrl.state, yaw_ddeg, ctrl.ctrl_hex),
                                 (expect_state, expect_yaw, expect_ctrl))
