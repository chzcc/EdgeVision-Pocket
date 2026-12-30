import binascii
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import json
import os
from pathlib import Path
import struct
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, call, patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from xml.etree import ElementTree

from web.gimbal_controller import (ControlError, DEAD_MAN_NS, FEEDBACK_NS, FOLLOW_DEAD_MAN_NS, FOLLOW_PROFILES, Feedback,
                                   GimbalController, HARD_LIMIT_MARGIN_DEG, MAX_RATE, PERIOD_NS, PITCH_LIMIT,
                                   PRESET_ACCEL, PRESET_MAX_RATE, PRESET_SETTLE_NS, PRESET_TOL_DEG,
                                   RECENTER_NS, YAW_LIMIT, decode_feedback, request_frame)
from web.server import Bridge, FRAME_FRESH_NS, LIVE_GIMBAL_PATHS, Studio, StudioServer, main, servo_telemetry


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
        self.studio.start_live()
        self.studio.gimbal.disarm()
        self.studio.cancel()
        self.studio.record(False)
        self.studio.framing_preset = "center"
        self.studio.auto_lock = False
        self.studio.eis_enabled = self.studio.gesture_record_enabled = False
        self.studio.eco_mode = True
        self.studio.iq_settings.update(profile="standard", range_mode="auto",
                                       split_preview=False, face_priority_ae=True)
        self.studio.gimbal.set_follow_profile("standard")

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

    def test_isp_controls_and_mock_iq(self):
        settings = (
            ("profile", {"profile": "cinema_warm"}, {"profile": "cinema_warm"}),
            ("range", {"range": "limited"}, {"range_mode": "limited"}),
            ("split", {"enable": True}, {"split_preview": True}),
            ("face_ae", {"enable": False}, {"face_priority_ae": False}),
        )
        for path, body, expected in settings:
            with self.subTest(path=path):
                self.assertEqual(self.request("/api/isp/" + path, body), (200, "application/json", expected))
        code, _, telemetry = self.request("/api/telemetry")
        self.assertEqual(code, 200)
        iq = telemetry["iq"]
        for _, _, expected in settings:
            self.assertEqual({key: iq[key] for key in expected}, expected)
        self.assertLess(iq["luma_p10"], iq["luma_p50"])
        self.assertLess(iq["luma_p50"], iq["luma_p90"])
        self.assertIn(iq["wb_cast"], {"warm", "neutral", "cool"})
        for field in ("highlight_clip_pct", "shadow_clip_pct", "face_luma", "wb_cb_err", "wb_cr_err",
                      "ae_ev_bias", "ae_shutter_ms", "ae_gain"):
            self.assertIsInstance(iq[field], (int, float))

    def test_isp_controls_reject_invalid_payloads(self):
        for path, body in (("profile", {"profile": "dlog"}), ("profile", {"profile": ["flat"]}),
                           ("range", {"range": "bt709"}), ("range", {"range": True}),
                           ("split", {"enable": 1}), ("face_ae", {"enable": "false"}),
                           ("split", {"enable": True, "extra": False}), ("face_ae", {})):
            with self.subTest(path=path, body=body):
                self.assertEqual(self.request("/api/isp/" + path, body)[0], 400)
        request = Request(self.url + "/api/isp/split", data=b'{"enable":false,"enable":true}',
                          headers={"Content-Type": "application/json"})
        with self.assertRaises(HTTPError) as error:
            urlopen(request, timeout=3)
        self.assertEqual(error.exception.code, 400)
        error.exception.close()
        self.assertFalse(self.studio.telemetry()["iq"]["split_preview"])

    def test_hardware_isp_mock_enable_apply_reset_and_restart(self):
        path = "/api/isp/hw/"
        read_only = dict(hw_ready=True, hw_writes_enabled=False, hw_locked_out=False)
        writable = dict(read_only, hw_writes_enabled=True)
        param = {"param": "contrast", "value": 1.01}
        self.assertEqual(self.request(path + "reset", {})[2], read_only)
        self.assertEqual(self.request(path + "param", param)[0], 409)
        self.assertEqual(self.request(path + "enable", {"enable": True})[2], writable)
        iq = self.request("/api/telemetry")[2]["iq"]
        self.assertEqual({field: iq[field] for field in writable}, writable)
        self.assertEqual(self.request(path + "param", param)[0], 200)
        self.assertEqual(self.studio.mock_hw_isp_values, {"contrast": 1.01})
        self.assertEqual(self.request(path + "param", {"param": "sharpness", "value": 1})[0], 409)
        self.assertEqual(self.request(path + "reset", {})[2], read_only)
        self.assertEqual(self.studio.mock_hw_isp_values, {})
        self.assertEqual(self.request(path + "param", param)[0], 409)
        self.assertEqual(self.request(path + "enable", {"enable": True})[0], 200)
        self.assertEqual(self.request("/api/live/stop", {})[0], 200)
        self.assertEqual(self.request(path + "enable", {"enable": True})[0], 409)
        self.assertEqual(self.request("/api/live/start", {})[0], 200)
        iq = self.request("/api/telemetry")[2]["iq"]
        self.assertEqual({field: iq[field] for field in read_only}, read_only)

    def test_hardware_isp_rejects_invalid_json_origin_and_numbers(self):
        path = "/api/isp/hw/"
        invalid = [
            ("enable", {"enable": 1}),
            ("enable", {"enable": True, "extra": 1}),
            ("reset", {"enable": False}),
            ("param", {"param": "exposure", "value": 1}),
            ("param", {"param": [], "value": 1}),
        ]
        invalid.extend(("param", {"param": "contrast", "value": value})
                       for value in (True, "1", float("nan"), float("inf"), float("-inf"), 10 ** 350))
        for action, body in invalid:
            with self.subTest(action=action, body=body):
                self.assertEqual(self.request(path + action, body)[0], 400)
        for body in (b"", b'{"enable":false,"enable":true}'):
            request = Request(self.url + path + "enable", data=body, headers={"Content-Type": "application/json"})
            with self.assertRaises(HTTPError) as error:
                urlopen(request, timeout=3)
            self.assertEqual(error.exception.code, 400)
            error.exception.close()
        self.assertEqual(self.request(path + "enable", {"enable": True}, {"Origin": "http://other.test"})[0], 403)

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

    def test_system_stats_cache_expires_after_one_second_and_on_pid_change(self):
        studio = Studio(start_worker=False)
        self.addCleanup(studio.close)
        bridge = Mock()
        bridge.process.pid = 11
        with patch("web.server.time.monotonic") as clock, patch.object(studio, "_read_system") as read:
            read.side_effect = [{"fd": 4}, {"fd": 5}, {"fd": 6}]
            clock.return_value = 1.0
            stats = studio._system(bridge)
            self.assertEqual(stats["fd"], 4)
            stats["fd"] = 0
            clock.return_value = 1.999
            self.assertEqual(studio._system(bridge)["fd"], 4)
            clock.return_value = 2.0
            self.assertEqual(studio._system(bridge)["fd"], 5)
            bridge.process.pid = 12
            self.assertEqual(studio._system(bridge)["fd"], 6)
            self.assertEqual(read.call_args_list, [call(11), call(11), call(12)])

    def test_milestones(self):
        code, _, data = self.request("/api/milestones")
        self.assertEqual(code, 200)
        self.assertEqual([card["id"] for card in data["cards"]],
                         ["A3", "C1", "C3", "D3", "P7-C", "E3/E4", "E5/E6", "F2-F6", "G1/G2"])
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

    def request_follow(self, epoch, sequence=1, enable=True, **extra):
        return self.request("/api/gimbal/follow", dict(enable=enable, epoch=epoch, sequence=sequence, **extra))

    def wait_for_gimbal(self, predicate):
        due = time.monotonic() + 0.85
        while True:
            gimbal = self.studio.gimbal.snapshot()
            if predicate(gimbal) or time.monotonic() >= due:
                return gimbal
            time.sleep(0.005)

    def test_live_stop_and_idempotent_restart(self):
        epoch = self.arm()["epoch"]
        self.request("/api/subject/select", {"track_id": 7})
        self.request("/api/record/start", {})
        self.assertEqual(self.request_follow(epoch)[0], 200)
        code, _, data = self.request("/api/live/stop", {})
        self.assertEqual((code, data["live_state"], data["gimbal_state"], data["recording"]),
                         (200, "STANDBY", "OBSERVE", False))
        self.assertEqual(self.request("/api/live/stop", {})[2]["epoch"], data["epoch"])
        telemetry = self.request("/api/telemetry")[2]
        self.assertEqual((telemetry["live_state"], telemetry["standby_supported"], telemetry["bridge_connected"],
                          telemetry["subject_id"]), ("STANDBY", True, False, None))
        self.assertEqual(telemetry["gimbal"]["ctrl_hex"], "90 90 00")
        for action in ("arm", "jog", "recenter", "follow"):
            self.assertEqual(self.request(f"/api/gimbal/{action}", {})[0], 403)
        self.assertEqual(self.request("/api/record/start", {})[0], 409)
        self.assertEqual(self.request("/api/recordings")[2], [])
        self.assertEqual(self.request("/api/milestones")[0], 200)
        code, _, live = self.request("/api/live/start", {})
        self.assertEqual((code, live["live_state"], live["gimbal_state"]), (200, "LIVE", "OBSERVE"))
        self.assertGreater(live["epoch"], data["epoch"])
        self.assertEqual(self.request("/api/live/start", {})[2]["epoch"], live["epoch"])
        self.assertEqual(self.studio.gimbal.snapshot()["nonzero_cmds"], 0)

    def test_follow_requires_arm_subject_current_epoch_and_sequence(self):
        self.assertEqual(self.request_follow(self.studio.gimbal.snapshot()["epoch"])[0], 403)
        epoch = self.arm()["epoch"]
        self.assertEqual(self.request_follow(epoch)[0], 403)
        epoch = self.arm()["epoch"]
        self.request("/api/subject/select", {"track_id": 7})
        self.assertEqual(self.request_follow(epoch - 1)[0], 409)
        self.assertEqual(self.request_follow(epoch, 2)[2]["gimbal_state"], "FOLLOW")
        self.assertEqual(self.request_follow(epoch, 2)[0], 409)
        self.assertEqual(self.request_follow(epoch, 1)[0], 409)
        self.assertEqual(self.request("/api/gimbal/jog", self.jog_body(4, 0))[0], 403)
        self.assertEqual(self.request("/api/gimbal/recenter", {})[0], 403)
        self.assertEqual(self.request_follow(epoch, 3, enable=False)[2]["gimbal_state"], "OBSERVE")
        self.assertEqual(self.studio.gimbal.snapshot()["ctrl_hex"], "90 90 00")

    def test_preset_endpoint_guards_and_execution(self):
        path = "/api/gimbal/preset"
        body = dict(enable=True, action="panorama", shots=3, sequence=1)
        self.assertEqual(self.request(path, dict(body, epoch=self.studio.gimbal.epoch))[0], 403)
        self.assertEqual(self.request("/api/live/stop", {})[0], 200)
        self.assertEqual(self.request(path, dict(body, epoch=self.studio.gimbal.epoch))[0], 403)
        self.assertEqual(self.request("/api/live/start", {})[0], 200)
        epoch = self.arm()["epoch"]
        body["epoch"] = epoch
        with patch.object(self.studio, "live_barrier_ns", time.perf_counter_ns() + 3_000_000_000):
            self.assertEqual(self.request(path, body)[0], 409)
        self.assertEqual(self.request(path, dict(body, end_yaw=51))[0], 400)
        self.assertEqual(self.request(path, dict(body, epoch=epoch - 1))[0], 409)
        code, _, data = self.request(path, body)
        self.assertEqual((code, data["gimbal_state"], data["epoch"]), (200, "PRESET", epoch))
        self.assertEqual(self.request(path, body)[0], 409)
        for command, payload, status in (
                ("arm", {"confirm": True, "epoch": epoch}, 409), ("recenter", {}, 403),
                ("jog", self.jog_body(4, 0), 403), ("follow", dict(enable=True, epoch=epoch, sequence=2), 403)):
            self.assertEqual(self.request(f"/api/gimbal/{command}", payload)[0], status)
        self.assertEqual(self.request(path, dict(enable=True, epoch=epoch, sequence=2))[0], 200)
        code, _, data = self.request(path, dict(enable=False))
        self.assertEqual((code, data["gimbal_state"]), (200, "OBSERVE"))
        gimbal = self.request("/api/telemetry")[2]["gimbal"]
        self.assertEqual((gimbal["yaw_dps"], gimbal["pitch_dps"], gimbal["preset"]["result"]), (0, 0, "cancelled"))

    def test_follow_uses_server_plan_and_expires_without_http(self):
        self.request("/api/subject/select", {"track_id": 12})
        epoch = self.arm()["epoch"]
        self.assertEqual(self.request("/api/telemetry")[2]["servo"]["status"], "active")
        with patch.object(self.studio.gimbal, "follow_plan", return_value=(48, -23)):
            code, _, data = self.request_follow(epoch, yaw_dps=-5, pitch_dps=5)
            self.assertEqual((code, data["gimbal_state"]), (200, "FOLLOW"))
            gimbal = self.wait_for_gimbal(lambda g: g["nonzero_cmds"] > 0)
            self.assertEqual((gimbal["yaw_dps"], gimbal["pitch_dps"], gimbal["roll_dps"], gimbal["ctrl_hex"]),
                             (10, -10, 0, "90 90 90"))
            gimbal = self.wait_for_gimbal(lambda g: g["state"] == "OBSERVE")
            self.assertEqual((gimbal["state"], gimbal["ctrl_hex"], gimbal["reason"]),
                             ("OBSERVE", "90 90 00", "dead-man timeout"))
            self.assertEqual(self.request_follow(epoch, 2)[0], 403)

    def test_mock_follow_moves_the_simulated_view(self):
        self.request("/api/subject/select", {"track_id": 12})
        initial = self.request("/api/telemetry")[2]
        epoch = self.arm()["epoch"]
        self.assertEqual(self.request_follow(epoch)[0], 200)
        gimbal = self.wait_for_gimbal(lambda g: g["mtr_yaw"] > 0.2)
        self.assertGreater(gimbal["mtr_yaw"], 0.2)
        latest = self.request("/api/telemetry")[2]
        self.assertEqual(latest["gimbal"]["state"], "FOLLOW")
        self.assertEqual(latest["servo"]["calibration_id"], "nominal_imx415_fl28_640x360")
        self.assertTrue(latest["servo"]["nominal"])
        self.assertNotEqual(latest["framing"]["anchor"], initial["framing"]["anchor"])

    def test_follow_cancel_estop_and_disarm_zero_both_axes(self):
        for path in ("/api/subject/cancel", "/api/gimbal/estop", "/api/gimbal/disarm"):
            with self.subTest(path=path), patch.object(self.studio.gimbal, "follow_slew", True), \
                    patch.object(self.studio.gimbal, "follow_plan", return_value=(3, -3)):
                self.request("/api/subject/select", {"track_id": 7})
                epoch = self.arm()["epoch"]
                self.assertEqual(self.request_follow(epoch)[0], 200)
                self.assertGreater(self.wait_for_gimbal(lambda g: g["nonzero_cmds"] > 0)["nonzero_cmds"], 0)
                self.assertEqual(self.request(path, {})[2]["gimbal_state"], "OBSERVE")
                gimbal = self.studio.gimbal.snapshot()
                self.assertEqual((gimbal["yaw_dps"], gimbal["pitch_dps"], gimbal["nonzero_cmds"]), (0, 0, 0))
                self.assertEqual(self.request_follow(epoch, 2)[0], 403)

    def test_f2_settings_endpoints(self):
        path = "/api/framing/preset"
        for preset, x in (("left_third", 0.33), ("right_third", 0.67), ("center", 0.5)):
            self.assertEqual(self.request(path, {"preset": preset})[2], {"preset": preset})
            framing = self.request("/api/telemetry")[2]["framing"]
            self.assertEqual((framing["preset"], framing["reference_x"], framing["reference_y"]), (preset, x, .35))
        self.assertEqual(self.request(path, {"preset": []})[0], 400)
        self.assertEqual(self.request(path, {"preset": "top"})[0], 400)
        self.assertEqual(self.request(path, {"preset": "center"}, {"Origin": "https://example.org"})[0], 403)
        self.request("/api/subject/select", {"track_id": 7})
        framing = self.request("/api/telemetry")[2]["framing"]
        self.assertEqual(framing["source"], "eye_midpoint")
        self.assertEqual(set(framing["face_points"]), {"left_eye", "right_eye", "nose"})

        path = "/api/subject/auto_lock"
        for invalid in (0, 1, None, "true"):
            self.assertEqual(self.request(path, {"enable": invalid})[0], 400)
        for enable in (True, False):
            self.assertEqual(self.request(path, {"enable": enable})[2], {"auto_lock": enable})
            data = self.request("/api/telemetry")[2]
            self.assertIs(data["auto_lock"], enable)
            self.assertFalse(data["gimbal"]["armed"])
            self.assertEqual(data["gimbal"]["nonzero_cmds"], 0)

        for profile in FOLLOW_PROFILES:
            self.assertEqual(self.request("/api/gimbal/profile", {"profile": profile})[2], {"follow_profile": profile})
            self.assertEqual(self.request("/api/telemetry")[2]["gimbal"]["follow_profile"], profile)
        self.assertEqual(self.request("/api/gimbal/profile", {"profile": "fast"})[0], 400)

    def test_media_option_endpoints_and_stale_live_barrier(self):
        options = (("/api/stabilization/eis", "eis_enabled", "eis", "enabled"),
                   ("/api/power/eco", "eco_mode", "bpu", "eco_mode"),
                   ("/api/record/gesture", "gesture_record_enabled", "gesture", "enabled"))
        for path, setting, group, key in options:
            with self.subTest(path=path):
                self.assertEqual(self.request(path, {"enable": 1})[0], 400)
                for enable in (True, False):
                    self.assertEqual(self.request(path, {"enable": enable})[2], {setting: enable})
                    data = self.request("/api/telemetry")[2]
                    self.assertIs(data[group][key], enable)
                    self.assertFalse(data["gimbal"]["armed"])
                    self.assertEqual(data["gimbal"]["nonzero_cmds"], 0)
        with patch.object(self.studio, "live_barrier_ns", time.perf_counter_ns() + 3_000_000_000):
            for path, setting, _, _ in options:
                with self.subTest(path=path):
                    self.assertEqual(self.request(path, {"enable": True})[0], 409)
                    self.assertFalse(getattr(self.studio, setting))

    def test_recordings_only_list_h264_files_and_basenames(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "shot.h264").write_bytes(b"example")
            (root / "shot.json").write_bytes(b"{}")
            (root / "directory.h264").mkdir()
            with patch.object(self.studio, "record_dir", root):
                code, _, items = self.request("/api/recordings")
                self.assertEqual(code, 200)
                self.assertEqual(items, [dict(name="shot.h264", bytes=7, mtime_s=(root / "shot.h264").stat().st_mtime)])
            with patch.object(self.studio, "record_dir", root / "missing"):
                self.assertEqual(self.request("/api/recordings")[2], [])

    def test_milestones_matrix_and_interview_questions(self):
        data = self.request("/api/milestones")[2]
        self.assertEqual([row["id"] for row in data["matrix"]], [f"P{p}-{part}" for p in range(9) for part in "ABC"])
        self.assertEqual({kind for row in data["matrix"] for kind in row["filters"]}, {"hardware", "offline", "pending"})
        self.assertEqual(len(data["questions"]), 6)
        self.assertTrue(all(row["question"] and row["answer"] and row["sources"] for row in data["questions"]))


class StudioLifecycleTest(unittest.TestCase):
    def test_x5_isp_settings_sync_on_start_and_appear_in_telemetry(self):
        with tempfile.TemporaryDirectory() as directory, patch("web.server.SerialPort") as serial, \
                patch("web.server.Bridge") as bridge:
            studio = Studio(mode="x5", no_gimbal=True, standby=True, start_worker=False,
                            record_dir=Path(directory))
            self.addCleanup(studio.close)
            media = bridge.return_value
            media.connected.return_value = True
            media.wait.return_value = {"recording": False}
            for setting, body in (("profile", {"profile": "portrait"}), ("range", {"range": "full"}),
                                  ("split", {"enable": True}), ("face_ae", {"enable": False})):
                studio.post("/api/isp/" + setting, body, time.perf_counter_ns())
            media.send.assert_not_called()
            studio.start_live()
            media.send.assert_has_calls([call("set_color_profile", {"profile": "portrait"}, reply=False),
                                         call("set_color_range", {"range": "full"}, reply=False),
                                         call("set_split_preview", {"enable": 1}, reply=False),
                                         call("set_ae_face_priority", {"enable": 0}, reply=False)])
            studio.post("/api/isp/range", {"range": "limited"}, time.perf_counter_ns())
            media.send.assert_called_with("set_color_range", {"range": "limited"}, reply=False)
            media.latest = {"camera": {"fresh": True, "frame_pts_ns": time.perf_counter_ns()},
                            "iq": {"profile": "portrait", "range_mode": "limited", "luma_p50": 0.55,
                                   "split_preview": True, "face_priority_ae": False, "ae_shutter_ms": 10.0}}
            iq = studio.telemetry()["iq"]
            for key, value in media.latest["iq"].items():
                self.assertEqual(iq[key], value)
            serial.assert_not_called()
            bridge_src = (Path(__file__).resolve().parents[1] / "src/app/studio_bridge.cpp").read_text(encoding="utf-8")
            self.assertIn('key == "profile" || key == "range"', bridge_src)

    def test_x5_hardware_isp_bridge_commands_and_status(self):
        path = "/api/isp/hw/"
        media = Mock()
        media.connected.return_value = True
        media.send.return_value = 9
        status = dict(hw_ready=True, hw_writes_enabled=False, hw_locked_out=False)
        media.latest = {"iq": status}
        studio = Studio(bridge=media, no_gimbal=True, start_worker=False)
        self.addCleanup(studio.close)
        cases = [
            ("enable", {"enable": True}, "set_hw_isp_enable", {"enable": 1}, True),
            ("param", {"param": "saturation", "value": 1.25}, "set_hw_isp_param",
             {"param": "saturation", "value": 1.25}, True),
            ("reset", {}, "reset_hw_isp", {}, False),
        ]
        for action, body, command, fields, enable in cases:
            with self.subTest(action=action):
                media.wait.return_value = dict(status, hw_writes_enabled=enable)
                self.assertEqual(studio.post(path + action, body, time.perf_counter_ns()), media.wait.return_value)
                media.send.assert_called_with(command, fields)
                media.wait.assert_called_with(9)
        iq = studio.telemetry()["iq"]
        self.assertEqual({field: iq[field] for field in status}, status)
        media.wait.side_effect = ControlError(409, "controller locked out")
        with self.assertRaisesRegex(ControlError, "controller locked out"):
            studio.post(path + "enable", {"enable": True}, time.perf_counter_ns())
        media.wait.side_effect = None
        media.wait.return_value = {"recording": False}
        media.close.return_value = 0
        media.connected.return_value = False
        self.assertFalse(studio.telemetry()["iq"]["hw_ready"])
        self.assertFalse(studio.telemetry()["iq"]["hw_writes_enabled"])

        bridge_src = (Path(__file__).resolve().parents[1] / "src/app/studio_bridge.cpp").read_text(encoding="utf-8")
        parser = bridge_src.split("Fields parse(", 1)[1].split("std::uint64_t integer(", 1)[0]
        self.assertRegex(parser, r'key == "param"\)\s*\{\s*if \(.*std::quoted\(value\)')

    def test_x5_no_gimbal_disables_motion_in_standby_and_live(self):
        with tempfile.TemporaryDirectory() as directory, patch("web.server.SerialPort") as serial, \
                patch("web.server.Bridge") as bridge_type:
            bridge = bridge_type.return_value
            bridge.connected.return_value = True
            bridge.close.return_value = 0
            bridge.wait.return_value = {"recording": False}
            bridge.latest = {}
            jpeg = b"\xff\xd8camera-only\xff\xd9"
            bridge.jpeg.return_value = jpeg
            studio = Studio(mode="x5", no_gimbal=True, standby=True, record_dir=Path(directory))
            with StudioServer(0, studio) as server:
                self.url = f"http://127.0.0.1:{server.server_port}"
                worker = threading.Thread(target=server.serve_forever)
                worker.start()
                try:
                    for state in ("STANDBY", "LIVE"):
                        if state == "LIVE":
                            self.assertEqual(StudioServerTest.request(self, "/api/live/start", {})[0], 200)
                        code, _, data = StudioServerTest.request(self, "/api/telemetry")
                        self.assertEqual((code, data["live_state"]), (200, state))
                        self.assertEqual((data["gimbal"]["no_gimbal"], data["gimbal"]["armed"]), (True, False))
                        with patch.object(studio.gimbal, "snapshot", side_effect=AssertionError("gimbal accessed")):
                            for path in LIVE_GIMBAL_PATHS:
                                with self.subTest(state=state, path=path):
                                    code, _, data = StudioServerTest.request(self, path, {})
                                    self.assertEqual((code, data), (403, {"error": "gimbal disabled (--no-gimbal)"}))
                    self.assertIsNone(studio.gimbal.port)
                    self.assertEqual(StudioServerTest.request(self, "/api/snapshot"), (200, "image/jpeg", jpeg))
                    self.assertEqual(StudioServerTest.request(self, "/api/live/stop", {})[0], 200)
                finally:
                    server.shutdown()
                    worker.join()
                    studio.close()
            serial.assert_not_called()
            bridge_src = (Path(__file__).resolve().parents[1] / "src/app/studio_bridge.cpp").read_text(encoding="utf-8")
            self.assertIn('key == "profile" || key == "range"', bridge_src)
            bridge_type.assert_called_once()
        mock = Studio(mode="mock", no_gimbal=True, start_worker=False)
        self.addCleanup(mock.close)
        self.assertFalse(mock.telemetry()["gimbal"]["no_gimbal"])

    def test_preset_jpeg_cache_is_bounded_fresh_and_timestamp_ordered(self):
        with tempfile.TemporaryDirectory() as directory:
            bridge = Bridge.__new__(Bridge)
            bridge.runtime = Path(directory)
            bridge._init_jpeg_cache()
            bridge.ready = lambda: True
            mono_ns = time.perf_counter_ns()
            bridge.latest = {"camera": {"jpeg_pts_ns": mono_ns}}
            image = bridge.runtime / "live.jpg"
            cached_ns = [mono_ns - (7 - i) * 40_000_000 for i in range(7)]
            frames = [b"\xff\xd8\xff\xe0\x00\x07JFIF\x00\xff\xef\x00\x11EP-PTS\x00"
                      + stamp.to_bytes(8, "big") + bytes([i]) + b"\xff\xd9"
                      for i, stamp in enumerate(cached_ns)]
            for jpeg in frames:
                replacement = image.with_suffix(".tmp")
                replacement.write_bytes(jpeg)
                replacement.replace(image)
                bridge._load_jpeg()
                self.assertEqual(bridge.jpeg(), jpeg)
            self.assertEqual(len(bridge.recent_jpegs), 6)
            stamp, data = bridge.preset_jpeg(cached_ns[2], -1)
            self.assertEqual(stamp, cached_ns[2])
            self.assertEqual(data, frames[2])
            self.assertEqual(bridge.preset_jpeg(cached_ns[2], stamp)[1], frames[3])
            self.assertEqual(bridge.preset_jpeg(cached_ns[2] + 1, -1)[1], frames[3])
            self.assertIsNone(bridge.preset_jpeg(cached_ns[-1] + 1, -1))
            self.assertIsNone(bridge.preset_jpeg(cached_ns[0] - 1_000_000_000, -1))
            image.write_bytes(b"corrupt")
            bridge._load_jpeg()
            self.assertIsNone(bridge.jpeg())
            self.assertEqual(bridge.preset_jpeg(cached_ns[-1], -1)[1], frames[-1])
            with patch("web.server.time.perf_counter_ns", return_value=mono_ns + 1_000_000_000):
                self.assertIsNone(bridge.preset_jpeg(cached_ns[-1], -1))

    def test_legacy_jpeg_cache_uses_monotonic_first_read(self):
        with tempfile.TemporaryDirectory() as directory:
            bridge = Bridge.__new__(Bridge)
            bridge.runtime = Path(directory)
            bridge._init_jpeg_cache()
            bridge.ready = lambda: True
            bridge.latest = {}
            jpeg = b"\xff\xd8legacy\xff\xd9"
            (bridge.runtime / "live.jpg").write_bytes(jpeg)
            with patch("web.server.time.perf_counter_ns", return_value=1_000_000_000):
                bridge._load_jpeg()
                self.assertEqual(bridge.jpeg(), jpeg)
            with patch("web.server.time.perf_counter_ns", return_value=1_010_000_000):
                self.assertIsNone(bridge.preset_jpeg(1_000_000_001, -1))
            self.assertEqual(list(bridge.recent_jpegs), [(1_000_000_000, jpeg)])

    def test_mjpeg_subscribers_share_one_file_read_per_sequence(self):
        with tempfile.TemporaryDirectory() as directory, ThreadPoolExecutor(max_workers=4) as pool:
            bridge = Bridge.__new__(Bridge)
            bridge.runtime = Path(directory)
            bridge._init_jpeg_cache()
            bridge.ready = lambda: True
            bridge.latest = {}
            stopping = threading.Event()
            image = bridge.runtime / "live.jpg"
            for seq in (1, 2):
                barrier = threading.Barrier(5, timeout=2)

                def reader(after_seq):
                    barrier.wait()
                    return bridge.wait_jpeg(after_seq, stopping)

                futures = [pool.submit(reader, seq - 1) for _ in range(4)]
                barrier.wait()
                data = b"\xff\xd8" + bytes((seq, 0)) + b"\xff\xd9"
                temp = image.with_suffix(".tmp")
                temp.write_bytes(data)
                temp.replace(image)
                original_open = Path.open
                with patch.object(Path, "open", autospec=True, side_effect=original_open) as opened:
                    bridge._load_jpeg()
                    bridge._load_jpeg()
                    entries = [future.result(timeout=2) for future in futures]
                    opened.assert_called_once_with(image, "rb")
                self.assertEqual((entries[0][0], entries[0][2]), (seq, data))
                self.assertTrue(all(entry is entries[0] for entry in entries))

    def test_preset_saver_keeps_final_shot_without_waiting_in_control(self):
        with tempfile.TemporaryDirectory() as directory:
            studio = Studio(record_dir=Path(directory), start_worker=False)
            started = threading.Event()
            release = threading.Event()
            now = 1_000_000_000
            gimbal = studio.gimbal
            gimbal.clock = lambda: now
            jpeg = b"\xff\xd8mock\xff\xd9"

            def snapshot():
                started.set()
                if not release.wait(3):
                    raise OSError("test did not release snapshot saver")
                return "image/jpeg", jpeg

            try:
                with patch.object(studio, "snapshot", side_effect=snapshot):
                    gimbal.arm(True)
                    epoch = gimbal.epoch
                    now += 1
                    studio.post("/api/gimbal/preset", dict(enable=True, epoch=epoch, sequence=1,
                                                        action="panorama", start_yaw=-0.5, end_yaw=0.5), now)
                    sequence = 1
                    for tick in range(1, 190):
                        now += PERIOD_NS
                        if tick % 15 == 0:
                            sequence += 1
                            gimbal.preset(True, epoch=epoch, sequence=sequence)
                        gimbal.tick()
                        if gimbal.preset_shot_index == 1:
                            self.assertTrue(started.wait(2))
                        if gimbal.state == "OBSERVE":
                            break
                    self.assertEqual((gimbal.state, gimbal.preset_shot_index), ("OBSERVE", 3))
                    release.set()
                    due = time.monotonic() + 2
                    manifest = {}
                    while time.monotonic() < due:
                        for path in studio.record_dir.glob("panorama-*/manifest.json"):
                            manifest = json.loads(path.read_text(encoding="utf-8"))
                        if len(manifest.get("shots", [])) == 3:
                            break
                        time.sleep(0.01)
                    self.assertEqual(manifest.get("mode"), "panorama")
                    self.assertEqual(manifest["shots"], ["shot_001.jpg", "shot_002.jpg", "shot_003.jpg"])
                    self.assertEqual(manifest["angles_deg"], [dict(yaw=0, pitch=0)] * 3)
                    for name in manifest["shots"]:
                        self.assertEqual((path.parent / name).read_bytes(), jpeg)
            finally:
                release.set()
                studio.close()

    def test_standby_command_line_keeps_both_modes_closed(self):
        for mode in ("mock", "x5"):
            with self.subTest(mode=mode), patch("web.server.signal.signal"), patch("web.server.sys.platform", "linux"), \
                    patch("web.server.StudioServer") as http, patch("web.server.SerialPort") as port, \
                    patch("web.server.Bridge") as bridge:
                server = http.return_value.__enter__.return_value
                server.server_port = 0
                server.serve_forever.side_effect = lambda: self.assertEqual(server.studio.status()["live_state"], "STANDBY")
                args = ["--mode", mode, "--standby"]
                if mode == "x5":
                    args += ["--bridge", "unused", "--record-dir", "unused"]
                self.assertEqual(main(args), 0)
                port.assert_not_called()
                bridge.assert_not_called()
                self.assertIsNone(server.studio.gimbal.worker)

    def test_x5_startup_failure_rolls_back_both_resources(self):
        with tempfile.TemporaryDirectory() as directory:
            for failed_stage in ("port", "spawn", "ready", "worker"):
                with self.subTest(stage=failed_stage):
                    studio = Studio(mode="x5", standby=True, record_dir=Path(directory))
                    with patch("web.server.SerialPort") as port, patch("web.server.Bridge") as bridge, \
                            patch.object(GimbalController, "start") as worker:
                        if failed_stage == "port":
                            port.side_effect = OSError("port unavailable")
                        elif failed_stage == "spawn":
                            bridge.side_effect = OSError("spawn failed")
                        elif failed_stage == "ready":
                            bridge.return_value.wait_ready.side_effect = ControlError(503, "no frames")
                        else:
                            worker.side_effect = RuntimeError("thread unavailable")
                        with self.assertRaises(ControlError) as failure:
                            studio.start_live()
                        self.assertEqual(failure.exception.status, 503)
                        self.assertEqual(port.return_value.close.call_count, int(failed_stage != "port"))
                        self.assertEqual(bridge.return_value.close.call_count, int(failed_stage in ("ready", "worker")))
                        self.assertEqual(studio.status()["live_state"], "STANDBY")
                        self.assertIsNone(studio.bridge)

    def test_x5_stop_order_with_active_recording(self):
        with tempfile.TemporaryDirectory() as directory, patch("web.server.SerialPort") as port, \
                patch("web.server.Bridge") as bridge:
            calls = Mock()
            calls.attach_mock(port, "open_port")
            calls.attach_mock(bridge, "start_bridge")
            media = bridge.return_value
            media.wait.side_effect = [{"recording": True}, {"recording": False}]
            studio = Studio(mode="x5", standby=True, start_worker=False, record_dir=Path(directory))
            self.addCleanup(studio.close)
            self.assertEqual(studio.start_live()["gimbal_state"], "OBSERVE")
            self.assertTrue(studio.record(True)["recording"])
            self.assertEqual(studio.stop_live()["live_state"], "STANDBY")
            operations = [call[0] for call in calls.mock_calls]
            self.assertLess(operations.index("open_port"), operations.index("start_bridge"))
            commands = [call.args[0] for call in media.send.call_args_list]
            self.assertEqual(commands, ["set_framing", "set_auto_lock", "record_start", "cancel", "record_stop"])
            self.assertLess(operations.index("start_bridge().close"), operations.index("open_port().close"))
            port.return_value.close.assert_called_once()

    def test_framing_settings_restore_and_forward_on_x5(self):
        with tempfile.TemporaryDirectory() as directory, patch("web.server.SerialPort"), \
                patch("web.server.Bridge") as bridge, patch("web.server.time.sleep"):
            studio = Studio(mode="x5", standby=True, start_worker=False, record_dir=Path(directory))
            self.addCleanup(studio.close)
            media = bridge.return_value
            media.wait.return_value = {"recording": False}
            stamp = time.perf_counter_ns()
            studio.post("/api/framing/preset", {"preset": "right_third"}, stamp)
            studio.post("/api/subject/auto_lock", {"enable": True}, stamp)
            studio.post("/api/gimbal/profile", {"profile": "cinema"}, stamp)
            media.send.assert_not_called()
            studio.start_live()
            self.assertTrue(studio.gimbal.follow_slew)
            self.assertEqual(studio.gimbal.snapshot()["follow_profile"], "cinema")
            media.send.assert_has_calls([call("set_framing", {"preset": "right_third"}, reply=False),
                                         call("set_auto_lock", {"enable": 1}, reply=False)])
            with self.assertRaises(ControlError) as stale:
                studio.post("/api/framing/preset", {"preset": "left_third"}, stamp)
            self.assertEqual(stale.exception.status, 409)
            live_stamp = time.perf_counter_ns()
            studio.post("/api/framing/preset", {"preset": "left_third"}, live_stamp)
            studio.post("/api/subject/auto_lock", {"enable": False}, live_stamp)
            studio.stop_live()
            media.send.reset_mock()
            studio.start_live()
            self.assertEqual(media.send.call_args_list, [call("set_framing", {"preset": "left_third"}, reply=False),
                                                         call("set_auto_lock", {"enable": 0}, reply=False)])

    def test_x5_auto_lock_telemetry_cannot_plan_motion(self):
        bridge = Mock()
        now = time.perf_counter_ns()
        bridge.latest = dict(camera=dict(fresh=True, frame_pts_ns=now - 1), tracks=[{"track_id": 7}],
                             subject_id=7, subject_epoch=2,
                             framing=dict(preset="center", reference_x=.5, reference_y=.65,
                                          anchor=[.4, .7], source="face_partial", face_points=None),
                             servo=servo_telemetry("active", yaw_rate=3, pitch_rate=-2))
        studio = Studio(bridge=bridge, start_worker=False)
        studio.auto_lock = True
        data = studio.telemetry()
        self.assertEqual(data["subject_id"], 7)
        self.assertEqual(data["framing"]["source"], "face_partial")
        self.assertEqual(data["servo"]["status"], "idle")
        self.assertFalse(data["gimbal"]["armed"])
        self.assertEqual(data["gimbal"]["nonzero_cmds"], 0)
        self.assertIsNone(studio._follow_plan(bridge, now, Feedback()))
        bridge.latest = {**bridge.latest, "tracks": [], "tracking_state": "searching",
                         "framing": {"anchor": None}, "servo": servo_telemetry("searching")}
        data = studio.telemetry()
        self.assertEqual((data["subject_id"], data["tracking_state"], data["servo"]["status"]),
                         (7, "searching", "idle"))
        self.assertIsNone(studio._follow_plan(bridge, now, Feedback()))

    def test_concurrent_x5_start_opens_only_one_port_and_bridge(self):
        with tempfile.TemporaryDirectory() as directory, patch("web.server.SerialPort") as port, \
                patch("web.server.Bridge") as bridge, ThreadPoolExecutor(max_workers=2) as pool:
            studio = Studio(mode="x5", standby=True, start_worker=False, record_dir=Path(directory))
            entered, release = threading.Event(), threading.Event()

            def wait_ready():
                entered.set()
                self.assertTrue(release.wait(2))

            bridge.return_value.wait_ready.side_effect = wait_ready
            bridge.return_value.wait.return_value = {"recording": False}
            try:
                first = pool.submit(studio.start_live)
                self.assertTrue(entered.wait(2))
                second = pool.submit(studio.start_live)
                release.set()
                self.assertEqual(first.result(timeout=2)["epoch"], second.result(timeout=2)["epoch"])
                port.assert_called_once()
                bridge.assert_called_once()
            finally:
                release.set()
                studio.close()

    def test_real_follow_plan_rejects_stale_or_reselected_observations(self):
        studio = Studio(standby=True)
        bridge = Mock()
        now = 1_000_000_000
        studio.subject_id, studio.subject_epoch = 7, 2
        bridge.latest = dict(camera=dict(fresh=True, frame_pts_ns=now - FRAME_FRESH_NS),
                             subject_id=7, subject_epoch=2, tracks=[{"track_id": 7}],
                             framing={"anchor": [0.4, 0.3]},
                             servo=servo_telemetry("active", yaw_rate=3, pitch_rate=-2))
        self.assertEqual(studio._follow_plan(bridge, now, Feedback()), (3, -2))
        self.assertIsNone(studio._follow_plan(bridge, now + 1, Feedback()))
        studio.subject_epoch = 3
        self.assertIsNone(studio._follow_plan(bridge, now, Feedback()))
        studio.subject_epoch = 2
        bridge.latest["tracks"].append({"track_id": 7})
        self.assertIsNone(studio._follow_plan(bridge, now, Feedback()))

    def test_follow_rejects_nonzero_plan_if_observation_changes_before_uart_write(self):
        for replacement in ("searching", "epoch", "frame", "generation"):
            with self.subTest(replacement=replacement):
                now = 2_000_000_000
                bridge = Mock(condition=threading.Condition())
                port = Mock(read=Mock(return_value=Feedback()))
                studio = Studio(mode="x5", bridge=bridge, port=port, start_worker=False)
                studio._set_subject_binding(7, 2)
                controller = studio.gimbal
                controller.clock = lambda: now
                frame_a = dict(camera=dict(fresh=True, frame_pts_ns=now - 1), subject_id=7, subject_epoch=2,
                               tracks=[{"track_id": 7}], tracking_state="locked", framing={"anchor": [.4, .3]},
                               servo=servo_telemetry("active", yaw_rate=3, pitch_rate=-2))
                bridge.latest = frame_a
                controller.tick()
                controller.arm(True)
                now += 1
                controller.follow(True, epoch=controller.epoch, sequence=1)
                now += PERIOD_NS
                controller.tick()
                now += PERIOD_NS
                controller.tick()
                self.assertTrue(any(controller.output))
                port.write.reset_mock()
                now += PERIOD_NS
                command = controller._command

                def change_observation(stamp, elapsed):
                    result = command(stamp, elapsed)
                    self.assertTrue(any(result))
                    if replacement == "generation":
                        studio._set_subject_binding(7, 2, advance=True)
                    else:
                        frame_b = {**frame_a, "camera": dict(fresh=True, frame_pts_ns=now - 1)}
                        if replacement == "searching":
                            frame_b.update(tracking_state="searching", tracks=[], servo=servo_telemetry("searching"))
                        elif replacement == "epoch":
                            frame_b.update(subject_epoch=3)
                        with bridge.condition:
                            bridge.latest = frame_b
                    return result

                with patch.object(controller, "_command", side_effect=change_observation):
                    controller.tick()
                port.write.assert_called_once_with(request_frame(lock_yaw=True))
                self.assertEqual((controller.state, controller.output), ("FOLLOW", (0, 0)))

    def test_x5_telemetry_reports_frame_age_and_freshness_at_30hz(self):
        studio = Studio(mode="x5", standby=True, start_worker=False)
        bridge = Mock()
        bridge.connected.return_value = True
        studio.bridge = bridge
        studio.live_state = "LIVE"
        now = 2_000_000_000
        with patch("web.server.time.perf_counter_ns", return_value=now):
            # 30 Hz bridge cadence (~33 ms) with 25 ms capture-to-publish latency -> age ~58 ms.
            bridge.latest = dict(camera=dict(fresh=True, frame_pts_ns=now - 58_000_000))
            camera = studio.telemetry()["camera"]
            self.assertTrue(camera["fresh"])
            self.assertEqual(camera["frame_age_ms"], 58.0)
            # At exact 150 ms boundary, still fresh.
            bridge.latest = dict(camera=dict(fresh=True, frame_pts_ns=now - FRAME_FRESH_NS))
            camera = studio.telemetry()["camera"]
            self.assertTrue(camera["fresh"])
            self.assertEqual(camera["frame_age_ms"], 150.0)
            # 1 ms past 150 ms boundary -> stale.
            bridge.latest = dict(camera=dict(fresh=True, frame_pts_ns=now - FRAME_FRESH_NS - 1_000_000))
            camera = studio.telemetry()["camera"]
            self.assertFalse(camera["fresh"])
            self.assertEqual(camera["frame_age_ms"], 151.0)

    def test_searching_holds_follow_at_zero_then_accepts_rebound_id(self):
        bridge = Mock()
        now = 2_000_000_000
        studio = Studio(bridge=bridge, start_worker=False)
        studio.subject_id, studio.subject_epoch = 7, 2
        controller = studio.gimbal
        controller.clock = lambda: now
        bridge.latest = dict(camera=dict(fresh=True, frame_pts_ns=now - 1), tracks=[{"track_id": 7}],
                             subject_id=7, subject_epoch=2, tracking_state="locked", framing={"anchor": [0.4, 0.3]},
                             servo=servo_telemetry("active", yaw_rate=3, pitch_rate=-2))
        controller.arm(True)
        now += 1
        controller.follow(True, epoch=controller.epoch, sequence=1)
        controller.tick()
        now += PERIOD_NS
        controller.tick()
        self.assertNotEqual(controller.output, (0, 0))
        now += PERIOD_NS
        bridge.latest = {**bridge.latest, "tracks": [], "framing": {"anchor": None},
                         "tracking_state": "searching", "servo": servo_telemetry("searching")}
        self.assertEqual(studio._follow_plan(bridge, now, Feedback()), (0, 0))
        controller.follow(True, epoch=controller.epoch, sequence=2)
        controller.tick()
        self.assertEqual((controller.state, controller.output), ("FOLLOW", (0, 0)))
        with patch("web.server.time.perf_counter_ns", return_value=now):
            sample = studio.telemetry()
        self.assertEqual((sample["subject_id"], sample["tracking_state"], sample["servo"]["status"]),
                         (7, "searching", "searching"))
        bridge.latest = {**bridge.latest, "subject_id": 8}
        self.assertIsNone(studio._follow_plan(bridge, now, Feedback()))
        bridge.latest = {**bridge.latest, "tracking_state": "locked", "tracks": [{"track_id": 8}],
                         "framing": {"anchor": [.5, .5]}, "servo": servo_telemetry("active", yaw_rate=1, pitch_rate=2)}
        now += PERIOD_NS
        controller.tick()
        self.assertEqual((controller.state, studio.subject_id, studio.subject_epoch), ("FOLLOW", 8, 2))
        now += PERIOD_NS
        controller.tick()
        self.assertNotEqual(controller.output, (0, 0))
        bridge.latest = {**bridge.latest, "subject_epoch": 3}
        self.assertIsNone(studio._follow_plan(bridge, now, Feedback()))

    def test_x5_media_options_restore_and_gesture_recording_telemetry(self):
        with tempfile.TemporaryDirectory() as directory, patch("web.server.SerialPort"), \
                patch("web.server.Bridge") as bridge:
            studio = Studio(mode="x5", standby=True, start_worker=False, record_dir=Path(directory))
            self.addCleanup(studio.close)
            media = bridge.return_value
            media.wait.return_value = {"recording": False}
            studio.post("/api/stabilization/eis", {"enable": True}, time.perf_counter_ns())
            studio.post("/api/power/eco", {"enable": False}, time.perf_counter_ns())
            studio.post("/api/record/gesture", {"enable": True}, time.perf_counter_ns())
            studio.start_live()
            media.send.assert_has_calls([call("set_eis", {"enable": 1}, reply=False),
                                         call("set_eco_mode", {"enable": 0}, reply=False),
                                         call("set_gesture_record", {"enable": 1}, reply=False)])
            studio.post("/api/power/eco", {"enable": True}, time.perf_counter_ns())
            media.send.assert_called_with("set_eco_mode", {"enable": 1}, reply=False)
            now = time.perf_counter_ns()
            media.latest = dict(camera=dict(fresh=True, frame_pts_ns=now - 1), record={"active": True},
                                bpu=dict(power_mode="active_30hz", eco_mode=True),
                                eis=dict(enabled=True, dx_px=-1, dy_px=2, retain_w=.9),
                                gesture=dict(enabled=True, cue="recording"))
            data = studio.telemetry()
            self.assertEqual(data["eis"], media.latest["eis"])
            self.assertEqual(data["gesture"], media.latest["gesture"])
            self.assertTrue(media.latest["bpu"].items() <= data["bpu"].items())
            self.assertEqual(data["bpu"]["power_tier"], "active")
            self.assertEqual(data["bpu"]["thermal_state"], "normal")
            self.assertIn("elapsed_s", data["record"])
            self.assertIsNotNone(studio.record_started)
            self.assertTrue(studio.status()["recording"])
            media.latest = {**media.latest, "record": {"active": False}, "bpu": dict(power_mode="eco_10hz", eco_mode=True)}
            data = studio.telemetry()
            self.assertEqual(data["bpu"]["power_mode"], "eco_10hz")
            self.assertFalse(data["record"]["active"])
            self.assertIsNone(studio.record_started)
            self.assertFalse(studio.status()["recording"])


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

    def test_preset_panorama_3shot_settle_and_complete(self):
        with self.assertRaises(ControlError) as failure:
            self.gimbal.preset(True, action="panorama", epoch=self.gimbal.epoch, sequence=1)
        self.assertEqual(failure.exception.status, 403)
        self.arm()
        epoch = self.gimbal.epoch
        self.gimbal.preset(True, action="panorama", epoch=epoch, sequence=1)
        self.assertEqual(self.gimbal.preset_waypoints, (-30, 0, 30))
        captures = []
        for tick in range(1, 2500):
            before = self.gimbal.snapshot()["preset"]
            previous = self.gimbal.output[0]
            if tick % 15 == 0:
                self.gimbal.preset(True, epoch=epoch, sequence=tick)
            self.advance()
            after = self.gimbal.snapshot()["preset"]
            yaw_rate, pitch_rate = self.gimbal.output
            self.assertLessEqual(abs(yaw_rate), PRESET_MAX_RATE)
            self.assertEqual(pitch_rate, 0)
            if after["settled"] or after["shot_index"] > before["shot_index"]:
                self.assertEqual(self.gimbal.output, (0, 0))
                self.assertEqual(self.gimbal.ctrl_hex, "90 90 90" if after["result"] == "running" else "90 90 00")
            else:
                self.assertLessEqual(abs(yaw_rate - previous), PRESET_ACCEL * PERIOD_NS / 1e9)
            if after["settled"] and not before["settled"]:
                settle_start = self.now
            if after["shot_index"] > before["shot_index"]:
                self.assertEqual(self.now - settle_start, PRESET_SETTLE_NS)
                captures.append(self.gimbal.feedback.mtr_yaw)
            if self.gimbal.state == "OBSERVE":
                break
        self.assertEqual((self.gimbal.state, after["result"], after["shot_index"]), ("OBSERVE", "completed", 3))
        self.assertEqual(len(captures), 3)
        for angle, waypoint in zip(captures, (-30, 0, 30)):
            self.assertLessEqual(abs(angle - waypoint), PRESET_TOL_DEG)

    def test_preset_motionlapse_velocity_and_completion(self):
        self.gimbal.feedback = Feedback(mtr_yaw=-4, mtr_pitch=5)
        self.arm()
        epoch = self.gimbal.epoch
        self.gimbal.preset(True, action="motionlapse", start_yaw=0, end_yaw=25, pitch=6,
                           duration_s=5, interval_s=1, epoch=epoch, sequence=1)
        rates = []
        for tick in range(1, 1000):
            if tick % 15 == 0:
                self.gimbal.preset(True, epoch=epoch, sequence=tick)
            self.advance()
            yaw_rate, pitch_rate = self.gimbal.output
            self.assertLessEqual(max(abs(yaw_rate), abs(pitch_rate)), PRESET_MAX_RATE)
            if tick == 1:
                self.assertLess(pitch_rate, 0)
                self.assertEqual(self.gimbal.preset_shot_index, 0)
            if self.gimbal.preset_sweep_ns is not None and 0.5e9 < self.now - self.gimbal.preset_sweep_ns < 4e9:
                rates.append(yaw_rate)
            if self.gimbal.state == "OBSERVE":
                break
        self.assertEqual(set(rates), {5.0})
        self.assertEqual((self.gimbal.state, self.gimbal.output), ("OBSERVE", (0, 0)))
        preset = self.gimbal.snapshot()["preset"]
        self.assertEqual((preset["result"], preset["shot_index"], preset["total"]), ("completed", 6, 6))

    def test_preset_revokes_at_both_signs_of_each_encoder_hard_limit(self):
        for axis, limit in (("mtr_yaw", YAW_LIMIT), ("mtr_pitch", PITCH_LIMIT)):
            for sign in (-1, 1):
                with self.subTest(axis=axis, sign=sign):
                    port = Mock()
                    port.read.return_value = Feedback()
                    self.gimbal = GimbalController(port, clock=lambda: self.now)
                    self.gimbal.tick()
                    self.arm()
                    self.gimbal.preset(True, action="panorama", pitch=8, epoch=self.gimbal.epoch, sequence=1)
                    self.advance()
                    self.assertTrue(all(self.gimbal.output))
                    limit_feedback = Feedback(**{axis: sign * (limit + HARD_LIMIT_MARGIN_DEG)})
                    self.gimbal.feedback = port.read.return_value = limit_feedback
                    self.advance()
                    self.assertEqual((self.gimbal.state, self.gimbal.reason, self.gimbal.preset_result),
                                     ("OBSERVE", "encoder soft limit", "cancelled"))
                    self.assertEqual((self.gimbal.output, self.gimbal.ctrl_hex), ((0, 0), "90 90 00"))
                    self.assertEqual(port.write.call_args.args[0], request_frame())

    def test_preset_cancels_on_uart_error_during_settle(self):
        port = Mock()
        port.read.return_value = Feedback(mtr_yaw=-30)
        self.gimbal = GimbalController(port, clock=lambda: self.now)
        self.gimbal.tick()
        self.arm()
        self.gimbal.preset(True, action="panorama", epoch=self.gimbal.epoch, sequence=1)
        self.advance()
        self.assertTrue(self.gimbal.preset_settled)
        self.assertEqual(port.write.call_args.args[0], request_frame(lock_yaw=True))
        port.read.side_effect = OSError("UART feedback timeout")
        self.advance()
        self.assertEqual((self.gimbal.state, self.gimbal.reason, self.gimbal.preset_result),
                         ("OBSERVE", "UART feedback timeout", "cancelled"))
        self.assertEqual((self.gimbal.output, self.gimbal.ctrl_hex), ((0, 0), "90 90 00"))
        self.advance()
        self.assertEqual(port.write.call_args.args[0], request_frame())

    def test_preset_rejects_out_of_range_and_enforces_deadman_and_estop(self):
        self.arm()
        epoch = self.gimbal.epoch
        for fields in (dict(start_yaw=-51), dict(end_yaw=51), dict(pitch=-26), dict(pitch=26),
                       dict(pitch=float("nan")), dict(shots=True),
                       dict(action="motionlapse", start_yaw=-50, end_yaw=50, duration_s=5)):
            with self.subTest(fields=fields), self.assertRaises(ControlError) as failure:
                self.gimbal.preset(True, epoch=epoch, sequence=1, **dict({"action": "panorama"}, **fields))
            self.assertEqual(failure.exception.status, 400)
        self.gimbal.preset(True, action="panorama", epoch=epoch, sequence=1)
        for _ in range(FOLLOW_DEAD_MAN_NS // PERIOD_NS - 1):
            self.advance()
        self.assertNotEqual(self.gimbal.output, (0, 0))
        self.now += PERIOD_NS
        with self.assertRaises(ControlError) as failure:
            self.gimbal.preset(True, epoch=epoch, sequence=2)
        self.assertEqual(failure.exception.status, 403)
        self.assertEqual((self.gimbal.state, self.gimbal.reason, self.gimbal.output),
                         ("OBSERVE", "dead-man timeout", (0, 0)))
        for reason in ("disarmed", "emergency stop", "missed UART tick", "encoder soft limit", "preset timed out"):
            with self.subTest(reason=reason):
                self.arm()
                self.gimbal.preset(True, action="panorama", pitch=8, epoch=self.gimbal.epoch, sequence=1)
                self.advance()
                self.assertTrue(all(self.gimbal.output))
                if reason == "missed UART tick":
                    self.advance(FEEDBACK_NS)
                elif reason == "encoder soft limit":
                    self.gimbal.feedback = replace(self.gimbal.feedback, mtr_yaw=YAW_LIMIT + HARD_LIMIT_MARGIN_DEG)
                    self.advance()
                elif reason == "preset timed out":
                    self.gimbal.preset_run_deadline_ns = self.now + PERIOD_NS
                    self.advance()
                    self.assertEqual(self.gimbal.preset_result, "timeout")
                else:
                    self.gimbal.disarm(reason)
                self.assertEqual((self.gimbal.state, self.gimbal.reason, self.gimbal.output), ("OBSERVE", reason, (0, 0)))
                self.gimbal.feedback = Feedback()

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
        self.assertEqual(self.jog(90, -15), (MAX_RATE, -MAX_RATE))
        self.advance()
        self.assertEqual(self.gimbal.snapshot()["roll_dps"], 0)
        self.assertEqual(self.jog(0, 0), (0, 0))
        self.assertEqual(self.gimbal.snapshot()["ctrl_hex"], "90 90 90")

    def test_soft_limits_use_encoder_signs_and_ignore_cam_yaw(self):
        for axis, angle, rates in (("mtr_yaw", YAW_LIMIT, (4, 1)), ("mtr_yaw", -YAW_LIMIT, (-4, 1)),
                                   ("mtr_pitch", PITCH_LIMIT, (1, -4)), ("mtr_pitch", -PITCH_LIMIT, (1, 4))):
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
        self.gimbal.feedback = Feedback(mtr_yaw=YAW_LIMIT)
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
            self.assertEqual(struct.unpack_from("<h", frame, 11)[0], 140 if yaw else 0)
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

    def test_follow_rejects_late_heartbeat_at_exact_deadline(self):
        self.gimbal.follow_plan = lambda now, feedback: (1, 2)
        self.arm()
        epoch = self.gimbal.snapshot()["epoch"]
        self.gimbal.follow(True, epoch=epoch, sequence=1)
        self.advance(FOLLOW_DEAD_MAN_NS - 1)
        self.assertEqual(self.gimbal.snapshot()["yaw_dps"], 1)
        self.now += 1
        with self.assertRaises(ControlError) as failure:
            self.gimbal.follow(True, epoch=epoch, sequence=2)
        self.assertEqual(failure.exception.status, 403)
        self.assertEqual((self.gimbal.snapshot()["state"], self.gimbal.snapshot()["ctrl_hex"]),
                         ("OBSERVE", "90 90 00"))

    def test_follow_profile_validation_and_clamp(self):
        self.gimbal.follow_plan = lambda now, feedback: (99, -99)
        self.assertEqual(FOLLOW_PROFILES, {"cinema": (6.0, 22.0), "standard": (10.0, 36.0), "sport": (14.0, 55.0)})
        for name, (max_rate, _) in FOLLOW_PROFILES.items():
            self.gimbal.set_follow_profile(name)
            self.assertEqual(self.gimbal.snapshot()["follow_profile"], name)
            self.assertEqual(self.gimbal._follow_rates(self.now), ((max_rate, -max_rate), None))
        for invalid in ("fast", [], None):
            with self.assertRaises(ControlError) as error:
                self.gimbal.set_follow_profile(invalid)
            self.assertEqual((error.exception.status, str(error.exception)), (400, "invalid follow profile"))
        self.assertEqual(self.gimbal.snapshot()["follow_profile"], "sport")

    def test_follow_slew_ramps_at_100_hz_and_bypasses_on_loss(self):
        self.gimbal = GimbalController(clock=lambda: self.now, follow_slew=True,
                                       follow_plan=lambda now, feedback: (4, -2))
        self.arm()
        self.gimbal.follow(True, epoch=self.gimbal.epoch, sequence=1)
        for i in range(1, 6):
            self.advance()
            self.assertEqual(self.gimbal.output, (i * 3 / 10, -i * 3 / 10))
        self.gimbal.follow_plan = lambda now, feedback: (-4, 2)
        self.advance()
        self.assertEqual(self.gimbal.output, (1.2, -1.2))
        self.advance(3 * PERIOD_NS)
        self.assertEqual(self.gimbal.output, (0.5, -0.5))
        self.gimbal.follow_plan = lambda now, feedback: None
        self.advance()
        self.assertEqual((self.gimbal.state, self.gimbal.output), ("OBSERVE", (0, 0)))

    def test_follow_tapers_and_holds_at_both_soft_limits(self):
        self.assertEqual((YAW_LIMIT, PITCH_LIMIT, HARD_LIMIT_MARGIN_DEG), (65.0, 35.0, 5.0))
        self.gimbal.follow_plan = lambda now, feedback: (12, -12)
        for yaw, pitch, expected in ((59.0, 29.0, (10, -10)), (60.5, 30.5, (7.5, -7.5)),
                                     (62.0, 33.5, (5, -2.5)), (-63.5, -33.5, (10, -10))):
            with self.subTest(yaw=yaw, pitch=pitch):
                self.gimbal.feedback = Feedback(mtr_yaw=yaw, mtr_pitch=pitch)
                self.assertEqual(self.gimbal._follow_rates(self.now), (expected, None))
        self.gimbal.follow_plan = lambda now, feedback: (-12, 12)
        self.assertEqual(self.gimbal._follow_rates(self.now), ((-2.5, 2.5), None))

        self.gimbal.follow_plan = lambda now, feedback: (6, -6)
        self.gimbal.follow_slew = True
        self.gimbal.feedback = Feedback()
        self.arm()
        self.gimbal.follow(True, epoch=self.gimbal.epoch, sequence=1)
        for _ in range(15):
            self.advance()
        self.assertEqual(self.gimbal.output, (4.5, -4.5))
        self.gimbal.feedback = Feedback(mtr_yaw=YAW_LIMIT, mtr_pitch=PITCH_LIMIT)
        self.advance()
        self.assertEqual((self.gimbal.state, self.gimbal.output), ("FOLLOW", (0, 0)))
        self.assertTrue(self.gimbal.snapshot()["boundary_hold"])
        self.assertEqual(self.gimbal.ctrl_hex, "90 90 90")
        self.gimbal.feedback = Feedback(mtr_yaw=69.9)
        self.advance()
        self.assertEqual((self.gimbal.state, self.gimbal.output, self.gimbal.ctrl_hex),
                         ("FOLLOW", (0, 0), "90 90 90"))
        self.gimbal.feedback = Feedback(mtr_yaw=69.9, mtr_pitch=39.9)
        self.gimbal.follow_plan = lambda now, feedback: (-6, 6)
        self.advance()
        self.advance()
        self.assertLess(self.gimbal.output[0], 0)
        self.assertGreater(self.gimbal.output[1], 0)
        self.assertFalse(self.gimbal.snapshot()["boundary_hold"])

    def test_follow_tick_revokes_on_loss_or_encoder_limit(self):
        for failure in ("loss", "yaw", "pitch"):
            with self.subTest(failure=failure):
                self.gimbal.follow_plan = lambda now, feedback: (4, -3)
                self.gimbal.feedback = Feedback(cam_yaw=179)
                self.arm()
                epoch = self.gimbal.snapshot()["epoch"]
                self.gimbal.follow(True, epoch=epoch, sequence=1)
                self.advance()
                self.assertEqual(self.gimbal.output, (4, -3))
                if failure == "loss":
                    self.gimbal.follow_plan = lambda now, feedback: None
                elif failure == "yaw":
                    self.gimbal.feedback = Feedback(mtr_yaw=YAW_LIMIT + HARD_LIMIT_MARGIN_DEG)
                else:
                    self.gimbal.feedback = Feedback(mtr_pitch=PITCH_LIMIT + HARD_LIMIT_MARGIN_DEG)
                self.advance()
                self.assertEqual((self.gimbal.state, self.gimbal.output, self.gimbal.ctrl_hex),
                                 ("OBSERVE", (0, 0), "90 90 00"))

    def test_follow_rejects_feedback_at_30_ms_or_with_fault(self):
        port = Mock()
        for feedback, age in ((Feedback(), 30_000_000), (Feedback(hw_err=1), 0), (Feedback(mode=3), 0)):
            with self.subTest(feedback=feedback, age=age):
                self.gimbal = GimbalController(port, clock=lambda: self.now, follow_plan=lambda now, fb: (2, 1))
                self.gimbal.feedback = Feedback()
                self.gimbal.feedback_ns = self.now
                self.arm()
                self.gimbal.feedback = feedback
                self.gimbal.feedback_ns = self.now - age
                with self.assertRaises(ControlError) as result:
                    self.gimbal.follow(True, epoch=self.gimbal.epoch, sequence=1)
                self.assertEqual(result.exception.status, 403)
                self.assertEqual((self.gimbal.state, self.gimbal.output), ("OBSERVE", (0, 0)))

    def test_follow_port_jitter_holds_one_tick_and_revokes_at_30_ms(self):
        port = Mock()
        port.read.return_value = Feedback()
        self.gimbal = GimbalController(port, clock=lambda: self.now, follow_slew=True,
                                       follow_plan=lambda now, feedback: (4, -3))
        self.gimbal.tick()
        self.arm()
        epoch = self.gimbal.epoch
        self.gimbal.follow(True, epoch=epoch, sequence=1)
        self.advance()
        self.assertNotEqual(port.write.call_args.args[0], request_frame())
        self.advance(25_000_000)
        self.assertEqual(port.write.call_args.args[0], request_frame(lock_yaw=True))
        self.assertEqual((self.gimbal.state, self.gimbal.epoch), ("FOLLOW", epoch))
        self.advance()
        self.assertNotEqual(port.write.call_args.args[0], request_frame())
        self.advance(FEEDBACK_NS)
        self.assertEqual(port.write.call_args.args[0], request_frame())
        self.assertEqual((self.gimbal.state, self.gimbal.reason), ("OBSERVE", "missed UART tick"))

    def test_distinct_unready_revocation_reasons(self):
        # Bridge frame stale while ARMED.
        live_ok = [True]
        gimbal = GimbalController(clock=lambda: self.now, live_ready=lambda: live_ok[0])
        gimbal.arm(True)
        live_ok[0] = False
        self.now += PERIOD_NS
        gimbal.tick()
        self.assertEqual((gimbal.state, gimbal.reason), ("OBSERVE", "bridge frame stale"))

        # UART feedback stale while ARMED on a port-backed controller.
        port = Mock()
        port.read.return_value = Feedback()
        gimbal = GimbalController(port, clock=lambda: self.now, live_ready=lambda: True)
        gimbal.feedback = Feedback()
        gimbal.feedback_ns = self.now
        gimbal.arm(True)
        gimbal.feedback_ns = self.now - 30_000_000
        self.now += PERIOD_NS
        gimbal.tick()
        self.assertEqual((gimbal.state, gimbal.reason), ("OBSERVE", "UART feedback stale"))

    def test_pre_write_recheck_blocks_expired_nonzero_uart_write(self):
        sent = []
        clock_val = [1_000_000_000]
        calls = [0]

        def clock():
            calls[0] += 1
            return clock_val[0]

        class Port:
            def write(self, frame):
                sent.append(frame)

            def read(self):
                return Feedback()

        gimbal = GimbalController(Port(), clock=clock, live_ready=lambda: True)
        gimbal.feedback = Feedback()
        gimbal.feedback_ns = clock_val[0]
        gimbal.arm(True)
        clock_val[0] += 1
        epoch = gimbal.epoch
        gimbal.jog(4.0, 0.0, epoch=epoch, sequence=1)
        # Advance clock right when _pre_write_valid calls clock() (after _command succeeds).
        gimbal.deadline_ns = clock_val[0] + PERIOD_NS + 1
        orig_pre_write = gimbal._pre_write_valid

        def jump_then_check():
            clock_val[0] += PERIOD_NS + 5_000_000  # Past deadline_ns right before UART write!
            gimbal.feedback_ns = clock_val[0]
            return orig_pre_write()

        gimbal._pre_write_valid = jump_then_check
        gimbal.tick(now=clock_val[0] + PERIOD_NS)
        self.assertEqual(sent[-1], request_frame())  # Zero-speed frame ONLY!
        self.assertEqual((gimbal.state, gimbal.output, gimbal.reason), ("OBSERVE", (0.0, 0.0), "dead-man timeout"))

    def test_studio_instance_id_changes_across_instances(self):
        a = Studio(standby=True, start_worker=False)
        b = Studio(standby=True, start_worker=False)
        self.addCleanup(a.close)
        self.addCleanup(b.close)
        self.assertTrue(a.status()["instance_id"])
        self.assertNotEqual(a.status()["instance_id"], b.status()["instance_id"])
        self.assertEqual(a.telemetry()["instance_id"], a.status()["instance_id"])

    def test_f2_follow_settings_require_current_epoch(self):
        studio = Studio()
        self.addCleanup(studio.close)
        studio.select_subject({"track_id": 7}, time.perf_counter_ns())
        studio.gimbal.arm(True)
        epoch = studio.gimbal.snapshot()["epoch"]
        studio.post("/api/gimbal/follow", {"enable": True, "epoch": epoch, "sequence": 1}, time.perf_counter_ns())
        for path, body in (("/api/framing/preset", {"preset": "left_third"}),
                           ("/api/framing/preset", {"preset": "left_third", "epoch": epoch - 1}),
                           ("/api/gimbal/profile", {"profile": "cinema"}),
                           ("/api/gimbal/profile", {"profile": "cinema", "epoch": epoch - 1})):
            with self.subTest(path=path, body=body), self.assertRaises(ControlError) as exc:
                studio.post(path, body, time.perf_counter_ns())
            self.assertEqual(exc.exception.status, 409)
        self.assertEqual(studio.post("/api/framing/preset", {"preset": "left_third", "epoch": epoch}, time.perf_counter_ns()),
                         {"preset": "left_third"})
        self.assertEqual(studio.post("/api/gimbal/profile", {"profile": "cinema", "epoch": epoch}, time.perf_counter_ns()),
                         {"follow_profile": "cinema"})


if __name__ == "__main__":
    unittest.main()
