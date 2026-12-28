import binascii
from dataclasses import replace
import json
import struct
import threading
import time
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from xml.etree import ElementTree

from web.gimbal_controller import (ControlError, DEAD_MAN_NS, Feedback, GimbalController,
                                   PERIOD_NS, RECENTER_NS, decode_feedback, request_frame)
from web.server import Studio, StudioServer


class StudioServerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.studio = Studio()
        cls.server = StudioServer(0, cls.studio)
        cls.thread = threading.Thread(target=cls.server.serve_forever)
        cls.thread.start()
        cls.url = f"http://127.0.0.1:{cls.server.server_port}"

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.studio.close()
        cls.thread.join()

    def setUp(self):
        self.studio.gimbal.disarm()
        self.studio.cancel()
        self.studio.record(False)

    def request(self, path, body=None, headers=None):
        request = Request(self.url + path, headers=headers or {})
        if body is not None:
            request.data = json.dumps(body).encode()
            request.add_header("Content-Type", "application/json")
        try:
            response = urlopen(request, timeout=3)
        except HTTPError as error:
            response = error
        with response:
            content_type = response.headers.get_content_type()
            data = response.read()
            if content_type == "application/json":
                data = json.loads(data)
            return response.code, content_type, data

    def arm(self):
        code, _, data = self.request("/api/gimbal/arm", {"confirm": True})
        self.assertEqual(code, 200, data)
        self._seq = 0
        return data

    def jog_body(self, yaw, pitch, epoch=None):
        self._seq = getattr(self, "_seq", 0) + 1
        return {
            "yaw_dps": yaw,
            "pitch_dps": pitch,
            "epoch": self.studio.gimbal.snapshot()["epoch"] if epoch is None else epoch,
            "sequence": self._seq,
        }

    def test_page_and_assets(self):
        code, content_type, data = self.request("/")
        self.assertEqual((code, content_type), (200, "text/html"))
        self.assertIn(b"EdgeVision Pocket Studio", data)
        for path, kind in (("/styles.css", "text/css"), ("/app.js", "text/javascript")):
            self.assertEqual(self.request(path)[:2], (200, kind))
        self.assertEqual(self.request("/server.py")[0], 404)

    def test_status_and_telemetry(self):
        code, _, status = self.request("/api/status")
        self.assertEqual(code, 200)
        self.assertEqual(status["mode"], "mock")
        self.assertEqual(status["gimbal_state"], "OBSERVE")
        self.assertFalse(status["armed"])
        self.assertFalse(status["bridge_connected"])
        self.assertFalse(status["recording"])
        self.assertGreaterEqual(status["uptime_s"], 0)
        code, _, data = self.request("/api/telemetry")
        self.assertEqual(code, 200)
        self.assertTrue({"camera", "bpu", "tracks", "subject_id", "framing", "sharpness",
                         "system", "gimbal", "record"} <= data.keys())
        self.assertEqual(data["gimbal"]["ctrl_hex"], "90 90 00")
        self.assertEqual(data["gimbal"]["nonzero_cmds"], 0)
        self.assertEqual(data["camera"]["width"], 640)

    def test_milestones(self):
        code, _, data = self.request("/api/milestones")
        self.assertEqual(code, 200)
        self.assertEqual([card["id"] for card in data["cards"]], ["A3", "C1", "C3", "D3", "P7-C"])
        soak = data["soak"]
        self.assertEqual((len(soak["temp_c"]), len(soak["rss_kib"]), len(soak["fd"])), (60, 59, 59))
        self.assertEqual((soak["temp_c"][0], max(soak["temp_c"]), soak["temp_c"][-1]), (57.26, 82.52, 82.52))
        self.assertEqual((soak["rss_kib"][-1], set(soak["fd"])), (32924, {105}))

    def test_observe_rejects_jog_and_recenter(self):
        self.assertEqual(self.request("/api/gimbal/jog", {"yaw_dps": 2, "pitch_dps": 0})[0], 403)
        self.assertEqual(self.request("/api/gimbal/jog", {})[0], 403)
        self.assertEqual(self.request("/api/gimbal/recenter", {})[0], 403)

    def test_arm_confirmation_and_disarm(self):
        for invalid in (False, 1, "true", None):
            self.assertEqual(self.request("/api/gimbal/arm", {"confirm": invalid})[0], 400)
        self.assertTrue(self.arm()["armed"])
        code, _, data = self.request("/api/gimbal/disarm", {})
        self.assertEqual((code, data["gimbal_state"], data["armed"]), (200, "OBSERVE", False))
        self.assertEqual(self.request("/api/gimbal/jog", {"yaw_dps": 0, "pitch_dps": 0})[0], 403)

    def test_dead_man_without_another_http_request(self):
        self.arm()
        code, _, data = self.request("/api/gimbal/jog", self.jog_body(2, 0))
        self.assertEqual((code, data["yaw_dps"]), (200, 2))
        due = time.monotonic() + 0.8
        while self.studio.gimbal.snapshot()["state"] == "ARMED" and time.monotonic() < due:
            time.sleep(0.01)
        gimbal = self.studio.gimbal.snapshot()
        self.assertEqual((gimbal["state"], gimbal["yaw_dps"], gimbal["reason"]), ("OBSERVE", 0, "dead-man timeout"))

    def test_estop_zeros_motion_and_cancels_subject(self):
        self.arm()
        self.assertEqual(self.request("/api/subject/select", {"track_id": 7})[0], 200)
        self.assertEqual(self.request("/api/gimbal/jog", self.jog_body(4, 2))[0], 200)
        code, _, reply = self.request("/api/gimbal/estop", {})
        self.assertEqual((code, reply["gimbal_state"], reply["subject_id"], reply["cancel_acknowledged"]),
                         (200, "OBSERVE", None, True))
        telemetry = self.request("/api/telemetry")[2]
        self.assertIsNone(telemetry["subject_id"])
        gimbal = telemetry["gimbal"]
        self.assertEqual((gimbal["yaw_dps"], gimbal["pitch_dps"], gimbal["nonzero_cmds"], gimbal["ctrl_hex"]),
                         (0, 0, 0, "90 90 00"))
        self.assertEqual(self.request("/api/gimbal/jog", {"yaw_dps": 1, "pitch_dps": 0})[0], 403)

    def test_select_coordinates_and_cancel(self):
        track = self.request("/api/telemetry")[2]["tracks"][0]
        x, y = (track["x1"] + track["x2"]) / 2, (track["y1"] + track["y2"]) / 2
        self.assertEqual(self.request("/api/subject/select", {"x": x, "y": y})[2]["subject_id"], track["track_id"])
        self.assertEqual(self.request("/api/subject/select", {"x": -1, "y": y})[0], 400)
        self.assertEqual(self.request("/api/subject/select", {"track_id": 700})[0], 409)
        self.assertEqual(self.request("/api/subject/cancel", {})[0], 200)
        self.assertIsNone(self.request("/api/telemetry")[2]["subject_id"])

    def test_record_start_and_stop(self):
        self.assertEqual(self.request("/api/record/start", {})[2], {"recording": True, "simulated": True})
        self.assertTrue(self.request("/api/status")[2]["recording"])
        self.assertTrue(self.request("/api/telemetry")[2]["record"]["active"])
        self.assertFalse(self.request("/api/record/stop", {})[2]["recording"])
        self.assertFalse(self.request("/api/status")[2]["recording"])

    def test_snapshot_and_stream_without_encoder(self):
        with patch.object(self.studio, "jpeg", return_value=None):
            code, content_type, data = self.request("/api/snapshot")
            self.assertEqual((code, content_type), (200, "image/svg+xml"))
            self.assertEqual(ElementTree.fromstring(data).tag, "{http://www.w3.org/2000/svg}svg")
            self.assertEqual(self.request("/api/stream.mjpg")[:2], (503, "application/json"))

    def test_mjpeg_headers_and_framing(self):
        frame = b"\xff\xd8test\xff\xd9"
        with patch.object(self.studio, "jpeg", side_effect=(frame, None)):
            with urlopen(self.url + "/api/stream.mjpg", timeout=3) as response:
                self.assertEqual(response.headers["Content-Type"], "multipart/x-mixed-replace; boundary=frame")
                self.assertEqual(response.read(), b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 8\r\n\r\n"
                                 + frame + b"\r\n--frame--\r\n")

    def test_cross_origin_command_denied(self):
        code, _, _ = self.request("/api/gimbal/arm", {"confirm": True}, {"Origin": "https://example.invalid"})
        self.assertEqual(code, 403)
        self.assertFalse(self.studio.status()["armed"])


class GimbalControllerTest(unittest.TestCase):
    def setUp(self):
        self.now = 1_000_000_000
        self.gimbal = GimbalController(clock=lambda: self.now)

    def advance(self, interval=PERIOD_NS):
        self.now += interval
        self.gimbal.tick()

    def arm(self):
        self.gimbal.arm(True)
        self._seq = 0
        self.now += 1

    def jog(self, yaw, pitch):
        self._seq = getattr(self, "_seq", 0) + 1
        return self.gimbal.jog(yaw, pitch, epoch=self.gimbal.snapshot()["epoch"], sequence=self._seq)

    def test_exact_400_ms_cutoff(self):
        self.arm()
        self.jog(4, 0)
        self.advance(DEAD_MAN_NS - 1)
        self.assertEqual(self.gimbal.snapshot()["yaw_dps"], 4)
        self.advance(1)
        self.assertEqual(self.gimbal.snapshot()["yaw_dps"], 0)
        self.assertEqual(self.gimbal.snapshot()["state"], "OBSERVE")

    def test_late_heartbeat_cannot_revive_expired_intent(self):
        self.arm()
        self.jog(4, 0)
        self.now += DEAD_MAN_NS
        with self.assertRaises(ControlError) as exc:
            self.jog(4, 0)
        self.assertEqual(exc.exception.status, 403)
        self.assertEqual(self.gimbal.snapshot()["state"], "OBSERVE")

    def test_nonzero_jog_requires_epoch_and_sequence(self):
        self.arm()
        with self.assertRaises(ControlError) as exc:
            self.gimbal.jog(2, 0)
        self.assertEqual(exc.exception.status, 409)

    def test_clamp_and_explicit_zero(self):
        self.arm()
        self.assertEqual(self.jog(90, -15), (8, -8))
        self.advance()
        self.assertEqual(self.gimbal.snapshot()["roll_dps"], 0)
        self.assertEqual(self.jog(0, 0), (0, 0))
        self.assertEqual(self.gimbal.snapshot()["ctrl_hex"], "90 90 00")

    def test_soft_limits_use_encoder_signs_and_ignore_cam_yaw(self):
        for axis, angle, rates in (("mtr_yaw", 25, (4, 1)), ("mtr_yaw", -25, (-4, 1)),
                                   ("mtr_pitch", 15, (1, -4)), ("mtr_pitch", -15, (1, 4))):
            with self.subTest(axis=axis, angle=angle):
                self.arm()
                self.gimbal.feedback = replace(Feedback(cam_yaw=-179), **{axis: angle})
                self.assertEqual(self.jog(*rates), (0, 0))
                self.assertEqual(self.gimbal.snapshot()["state"], "OBSERVE")
                self.now += 1
                self.arm()
                inward = tuple(-rate for rate in rates)
                self.assertEqual(self.jog(*inward), inward)
                self.gimbal.disarm()
                self.now += 1
        self.gimbal.feedback = Feedback(cam_yaw=179)
        self.arm()
        self.assertEqual(self.jog(2, 0), (2, 0))

    def test_soft_limit_at_tick_revokes_both_axes(self):
        self.arm()
        self.jog(4, 1)
        self.advance()
        self.gimbal.feedback = Feedback(mtr_yaw=25)
        self.advance()
        gimbal = self.gimbal.snapshot()
        self.assertEqual((gimbal["yaw_dps"], gimbal["pitch_dps"], gimbal["state"]), (0, 0, "OBSERVE"))

    def test_recenter_success_and_bounded_timeout(self):
        self.gimbal.feedback = Feedback(mtr_yaw=8.38, cam_yaw=-179)
        self.arm()
        self.gimbal.recenter()
        for _ in range(600):
            self.advance()
            data = self.gimbal.snapshot()
            self.assertEqual((data["yaw_dps"], data["pitch_dps"], data["ctrl_hex"]), (0, 0, "90 90 00"))
            if data["state"] == "OBSERVE":
                break
        self.assertEqual(data["recenter_result"], "centered")
        self.assertLessEqual(abs(data["mtr_yaw"]), 1.5)
        self.gimbal.feedback = Feedback(mtr_yaw=10)
        self.arm()
        self.gimbal.recenter()
        self.advance(RECENTER_NS)
        data = self.gimbal.snapshot()
        self.assertEqual((data["state"], data["recenter_result"], data["ctrl_hex"]), ("OBSERVE", "timeout", "90 90 00"))

    def test_old_epoch_and_reordered_heartbeats_rejected(self):
        self.arm()
        epoch = self.gimbal.snapshot()["epoch"]
        self.gimbal.jog(3, 0, epoch=epoch, sequence=2)
        self.now += 1
        self.gimbal.jog(0, 0, epoch=epoch, sequence=3)
        self.now += 1
        with self.assertRaises(ControlError) as failure:
            self.gimbal.jog(3, 0, epoch=epoch, sequence=2)
        self.assertEqual(failure.exception.status, 409)
        self.gimbal.disarm()
        self.arm()
        with self.assertRaises(ControlError) as failure:
            self.gimbal.jog(3, 0, epoch=epoch, sequence=4)
        self.assertEqual(failure.exception.status, 409)

    def test_xf_frame_bytes_crc_and_named_feedback(self):
        for yaw, pitch, control in ((0, 0, 0), (100, -3.1, 0x90), (0, 2, 0x90)):
            frame = request_frame(yaw, pitch)
            self.assertEqual(len(frame), 40)
            self.assertEqual(frame[:4], bytes.fromhex("a9 5b 00 00"))
            self.assertEqual(frame[4:7], b"\x90\x00\x00")
            self.assertEqual(frame[7], 0x90)
            self.assertEqual(frame[10], control)
            self.assertEqual(struct.unpack_from("<h", frame, 8)[0], round(pitch * 10))
            self.assertEqual(struct.unpack_from("<h", frame, 11)[0], 80 if yaw else 0)
            self.assertEqual(frame[13:38], bytes(25))
            self.assertEqual(int.from_bytes(frame[-2:], "big"), binascii.crc_hqx(frame[:38], 0))
        body = bytes.fromhex("b5 9a 26 00 09 00") + struct.pack("<9h", 1, 2, 3, 11, 22, -17900, 1501, 997, -2501)
        reply = body + binascii.crc_hqx(body, 0).to_bytes(2, "big")
        feedback = decode_feedback(reply)
        self.assertEqual((feedback.cam_roll, feedback.cam_pitch, feedback.cam_yaw), (0.11, 0.22, -179))
        self.assertEqual((feedback.mtr_yaw, feedback.mtr_pitch, feedback.mode), (-25.01, 15.01, 4))
        with self.assertRaises(ValueError):
            decode_feedback(reply[:-1] + bytes([reply[-1] ^ 1]))

    def test_missing_feedback_revokes_and_recovery_observes(self):
        class Port:
            fail = False
            sent = []

            def write(self, frame):
                self.sent.append(frame)

            def read(self):
                if self.fail:
                    raise OSError("feedback timeout")
                return Feedback()

        port = Port()
        self.gimbal = GimbalController(port, clock=lambda: self.now)
        self.gimbal.tick()
        self.arm()
        self.jog(2, 3)
        port.fail = True
        self.advance()
        self.assertEqual(self.gimbal.snapshot()["state"], "OBSERVE")
        port.fail = False
        self.advance()
        self.assertEqual(port.sent[-1], request_frame())
        self.assertEqual(self.gimbal.snapshot()["state"], "OBSERVE")


if __name__ == "__main__":
    unittest.main()
