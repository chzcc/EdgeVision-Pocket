"""Run with `python -B web/server.py` for the offline Pocket Studio."""

import argparse
from collections import deque
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
import os
from pathlib import Path
import shutil
import signal
import stat
import subprocess
import sys
import tempfile
import threading
import time
from urllib.parse import urlsplit
from uuid import uuid4

if __package__:
    from .gimbal_controller import ControlError, GimbalController, SerialPort
    from .milestones_data import MILESTONES
else:
    from gimbal_controller import ControlError, GimbalController, SerialPort
    from milestones_data import MILESTONES


WEB = Path(__file__).resolve().parent
STATIC = {"/": ("index.html", "text/html"), "/styles.css": ("styles.css", "text/css"),
          "/app.js": ("app.js", "text/javascript")}
FRAME_FRESH_NS = 150_000_000
MOCK_FRAME_NS = 1_000_000_000 // 30
NOMINAL_FOCAL_PX = 322.0
CALIBRATION_ID = "nominal_imx415_fl28_640x360"
FRAMING_REFERENCES = {"center": 0.50, "left_third": 0.33, "right_third": 0.67}
MEDIA_OPTIONS = {
    "/api/stabilization/eis": ("eis_enabled", "set_eis"),
    "/api/power/eco": ("eco_mode", "set_eco_mode"),
    "/api/record/gesture": ("gesture_record_enabled", "set_gesture_record"),
}
ISP_OPTIONS = {
    "/api/isp/profile": ("profile", "profile", "set_color_profile", ("standard", "flat", "cinema_warm", "portrait")),
    "/api/isp/range": ("range_mode", "range", "set_color_range", ("auto", "limited", "full")),
    "/api/isp/split": ("split_preview", "enable", "set_split_preview", ()),
    "/api/isp/face_ae": ("face_priority_ae", "enable", "set_ae_face_priority", ()),
}
ISP_DEFAULTS = dict(profile="standard", range_mode="auto", split_preview=False, face_priority_ae=True)
HW_ISP_COMMANDS = {
    "/api/isp/hw/enable": "set_hw_isp_enable",
    "/api/isp/hw/param": "set_hw_isp_param",
    "/api/isp/hw/reset": "reset_hw_isp",
}
HW_ISP_PARAMS = ("contrast", "saturation", "sharpness")
HW_ISP_STATUS = dict(hw_ready=False, hw_writes_enabled=False, hw_locked_out=False)
LIVE_GIMBAL_PATHS = ("/api/gimbal/arm", "/api/gimbal/jog", "/api/gimbal/follow",
                     "/api/gimbal/recenter", "/api/gimbal/preset")
JPEG_MAX_AGE_NS = 750_000_000
PRESET_JPEG_WINDOW_NS = 250_000_000
JPEG_PTS_TAG = b"EP-PTS\x00"


def servo_telemetry(status="idle", yaw=0.0, pitch=0.0, yaw_rate=0.0, pitch_rate=0.0):
    return dict(status=status, calibration_id=CALIBRATION_ID, nominal=True,
                yaw_err_deg=yaw, pitch_err_deg=pitch, planned_yaw_dps=yaw_rate, planned_pitch_dps=pitch_rate)


def framing_telemetry(preset, *, rotated=False):
    x = FRAMING_REFERENCES[preset]
    return dict(preset=preset, reference_x=1 - x if rotated else x,
                reference_y=0.65 if rotated else 0.35, anchor=None, source="invalid", face_points=None)


def fresh_frame(camera, now):
    stamp = camera.get("frame_pts_ns")
    return camera.get("fresh") and type(stamp) is int and 0 <= now - stamp <= FRAME_FRESH_NS


def finite_unit(value):
    return type(value) in (float, int) and 0 <= value <= 1


def hit(track, x, y):
    return track["x1"] <= x < track["x2"] and track["y1"] <= y < track["y2"]


def unique_isp_object(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError("duplicate ISP setting")
    return result


class Bridge:
    def __init__(self, command, runtime):
        self.runtime = runtime
        self.condition = threading.Condition()
        self.latest = {}
        self.observed = 0.0
        self.eof = False
        self.serial = 0
        self.pending = {}
        self.motion_context = None
        self._init_jpeg_cache()
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        self.reader = threading.Thread(target=self._read, name="studio-bridge")
        self.jpeg_loader = threading.Thread(target=self._load_jpegs, name="studio-jpeg")
        try:
            os.set_blocking(self.process.stdin.fileno(), False)
            self.reader.start()
            self.jpeg_loader.start()
        except BaseException:
            self.process.kill()
            if self.reader.ident is None:
                self.process.communicate()
            else:
                self.process.stdin.close()
                self.process.wait()
                self.reader.join()
            raise

    def _init_jpeg_cache(self):
        self.jpeg_condition = threading.Condition()
        self.jpeg_stop = threading.Event()
        self.recent_jpegs = deque(maxlen=6)
        self._jpeg_identity = self._jpeg_entry = None
        self._jpeg_seq = 0

    def _read(self):
        previous_motion_context = None
        try:
            with io.BufferedReader(self.process.stdout) as stdout:
                for line in stdout:
                    try:
                        message = json.loads(line)
                    except (ValueError, UnicodeError):
                        continue
                    if not isinstance(message, dict):
                        continue
                    with self.condition:
                        if message.get("type") == "telemetry":
                            self.latest = message
                            self.observed = time.monotonic()
                        elif message.get("type") == "ack" and message.get("id") in self.pending:
                            self.pending[message["id"]] = message
                        self.condition.notify_all()
                    if message.get("type") == "telemetry" and self.motion_context is not None:
                        context = self.motion_context()
                        if context != previous_motion_context:
                            try:
                                self.send("motion_context", context, reply=False)
                                previous_motion_context = context
                            except (ControlError, ValueError, OSError):
                                pass
        finally:
            with self.condition:
                self.observed = 0.0
                self.eof = True
                self.condition.notify_all()
            self._stop_jpegs()

    def connected(self):
        return time.monotonic() - self.observed < 0.5 and self.process.poll() is None

    def ready(self):
        return self.connected() and fresh_frame(self.latest.get("camera", {}), time.perf_counter_ns())

    def wait_ready(self):
        with self.condition:
            self.condition.wait_for(lambda: self.ready() or self.eof, timeout=8)
            if not self.ready():
                raise ControlError(503, "media bridge did not produce a fresh frame")

    def send(self, command, fields=None, *, reply=True):
        with self.condition:
            if self.process.poll() is not None:
                raise ControlError(503, "media bridge exited")
            self.serial += 1
            ident = self.serial
            data = json.dumps({"cmd": command, "id": ident, **(fields or {})}, allow_nan=False).encode() + b"\n"
            try:
                if os.write(self.process.stdin.fileno(), data) != len(data):
                    raise OSError("short bridge command")
            except OSError as exc:
                raise ControlError(503, "media bridge command channel unavailable") from exc
            if reply:
                self.pending[ident] = None
            return ident

    def wait(self, ident, timeout=2.0):
        with self.condition:
            try:
                ok = self.condition.wait_for(lambda: self.pending[ident] is not None or self.eof, timeout)
                result = self.pending[ident] if ok else None
            finally:
                self.pending.pop(ident)
        if result is None:
            raise ControlError(503, "media bridge did not acknowledge the command")
        if not result.get("ok"):
            raise ControlError(409, result.get("error", "media command rejected"))
        return result

    def _stop_jpegs(self):
        self.jpeg_stop.set()
        with self.jpeg_condition:
            self.jpeg_condition.notify_all()

    def _load_jpegs(self):
        while not self.jpeg_stop.is_set():
            if self.ready() and self.runtime is not None:
                self._load_jpeg()
            self.jpeg_stop.wait(0.02)

    @staticmethod
    def _jpeg_file_key(info):
        return info.st_dev, info.st_ino, info.st_mtime_ns, info.st_ctime_ns, info.st_size

    def _load_jpeg(self):
        path = self.runtime / "live.jpg"
        try:
            if self._jpeg_file_key(path.stat()) == self._jpeg_identity:
                return
            with path.open("rb") as image:
                # Recheck the opened inode because the publisher replaces the path atomically.
                identity = self._jpeg_file_key(os.fstat(image.fileno()))
                if identity == self._jpeg_identity:
                    return
                data = image.read(1024 * 1024 + 1)
        except OSError:
            identity, data = None, b""
        self._jpeg_identity = identity
        valid = 4 < len(data) <= 1024 * 1024 and data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9")
        stamp = self._jpeg_pts(data) if valid else None
        now = time.perf_counter_ns()
        with self.jpeg_condition:
            previous = self.recent_jpegs[-1] if self.recent_jpegs else None
            if valid and stamp is None and "jpeg_pts_ns" not in self.latest.get("camera", {}):
                stamp = previous[0] if previous and previous[1] == data else now
            if stamp is None or not 0 <= now - stamp <= JPEG_MAX_AGE_NS:
                if self._jpeg_entry is not None:
                    self._jpeg_entry = None
                    self.jpeg_condition.notify_all()
            elif previous is None or stamp > previous[0]:
                self._jpeg_seq += 1
                self._jpeg_entry = (self._jpeg_seq, stamp, data)
                self.recent_jpegs.append((stamp, data))
                self.jpeg_condition.notify_all()

    def _current_jpeg(self, after_seq):
        entry = self._jpeg_entry
        if (entry is not None and entry[0] > after_seq and self.ready()
                and 0 <= time.perf_counter_ns() - entry[1] <= JPEG_MAX_AGE_NS):
            return entry
        return None

    def jpeg(self):
        with self.jpeg_condition:
            entry = self._current_jpeg(0)
            return entry[2] if entry else None

    def wait_jpeg(self, after_seq, stopping):
        deadline = time.monotonic() + JPEG_MAX_AGE_NS / 1e9
        with self.jpeg_condition:
            while not self.jpeg_stop.is_set() and not stopping.is_set():
                entry = self._current_jpeg(after_seq)
                if entry is not None:
                    return entry
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self.jpeg_condition.wait(remaining)
        return None

    @staticmethod
    def _jpeg_pts(data):
        offset = 2
        while (offset + 4 <= len(data) and data[offset] == 0xff
               and 0xe0 <= data[offset + 1] <= 0xef):
            size = int.from_bytes(data[offset + 2:offset + 4], "big")
            end = offset + 2 + size
            if size < 2 or end > len(data):
                break
            tag_start = offset + 4
            stamp_start = tag_start + len(JPEG_PTS_TAG)
            if (data[offset + 1] == 0xef and end == stamp_start + 8
                    and data[tag_start:stamp_start] == JPEG_PTS_TAG):
                return int.from_bytes(data[stamp_start:end], "big")
            offset = end
        return None

    def preset_jpeg(self, settled_ns, after_ns):
        now = time.perf_counter_ns()
        with self.jpeg_condition:
            return next(((stamp, data) for stamp, data in self.recent_jpegs
                         if after_ns < stamp <= now and now - stamp <= JPEG_MAX_AGE_NS
                         and 0 <= stamp - settled_ns <= PRESET_JPEG_WINDOW_NS), None)

    def close(self):
        self._stop_jpegs()
        self.jpeg_loader.join()
        try:
            self.send("quit", reply=False)
        except ControlError:
            pass
        rc = None
        try:
            self.process.stdin.close()
        finally:
            try:
                rc = self.process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    rc = self.process.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    rc = self.process.wait()
            self.reader.join()
        return rc


class Studio:
    def __init__(self, bridge=None, port=None, record_dir=None, *, start_worker=True,
                 mode=None, standby=False, bridge_command=None, runtime=None, no_gimbal=False):
        self.bridge, self.record_dir = bridge, record_dir
        self.mode = mode or ("x5" if bridge else "mock")
        self.no_gimbal = self.mode == "x5" and no_gimbal
        self.instance_id = uuid4().hex[:12]
        self.bridge_command, self.runtime = bridge_command, runtime
        self.session_seq = 0
        self.last_stop_mono = None
        self.last_stop_error = None
        self.start_worker = start_worker
        self.start = time.monotonic()
        self.lifecycle = threading.RLock()
        self.closed = False
        self.live_state = "STANDBY" if standby or (self.mode == "x5" and bridge is None) else "LIVE"
        self.live_barrier_ns = -1
        self.stop_requested = False
        self.subject_lock = threading.Lock()
        self.subject_binding_lock = threading.Lock()
        self.subject_id = None
        self.subject_epoch = None
        self.subject_generation = 0
        self.subject_barrier = -1
        self.framing_preset = "center"
        self.auto_lock = False
        self.eis_enabled = False
        self.eco_mode = True
        self.gesture_record_enabled = False
        self.iq_settings = dict(ISP_DEFAULTS)
        self.mock_hw_isp_values = {}
        self.mock_hw_isp_writes = False
        self.record_lock = threading.Lock()
        self.record_state_lock = threading.Lock()
        self.record_started = None
        self.record_sample = None
        self.system_lock = threading.Lock()
        self.system_cache = None
        self.mock_lock = threading.Lock()
        self.mock_key = self.mock_sample = None
        self.mock_active = False
        # An entire 60 s run at 0.5 s intervals fits in the queue, including the final shot.
        self.preset_shots = deque(maxlen=128) if record_dir is not None else None
        self.preset_saver_stop = threading.Event()
        self.preset_saver = None
        self.gimbal = self._controller(None if self.no_gimbal else port, bridge)
        if self.live_state == "STANDBY":
            self.gimbal.feedback = None
            if not standby:
                self.start_live()
        elif start_worker and not self.no_gimbal:
            self.gimbal.start()

    def _controller(self, port, bridge, epoch=0):
        return GimbalController(port, live_ready=lambda: not self.no_gimbal and self.live_state == "LIVE"
                                and not self.stop_requested
                                and (bridge.ready() if bridge else self.mode == "mock"),
                                follow_plan=lambda now, feedback: self._follow_plan(bridge, now, feedback,
                                                                                    guarded=port is not None),
                                initial_epoch=epoch, follow_slew=(self.mode == "x5"),
                                enable_jerk_limit=(self.mode == "x5"), preset_shots=self.preset_shots)

    def start_live(self):
        with self.lifecycle:
            if self.closed:
                raise ControlError(503, "Studio is shutting down")
            if self.live_state == "LIVE":
                return self.status()
            port = bridge = controller = None
            try:
                if self.mode == "x5":
                    if self.last_stop_mono is not None:
                        cooldown = 1.0 - (time.monotonic() - self.last_stop_mono)
                        if cooldown > 0:
                            time.sleep(cooldown)
                    if not self.no_gimbal:
                        port = SerialPort()
                    self.record_dir.mkdir(parents=True, exist_ok=True)
                    self.session_seq += 1
                    session_runtime = None
                    if self.runtime is not None:
                        session_runtime = self.runtime / f"session-{self.session_seq}"
                        session_runtime.mkdir(parents=True, exist_ok=False)
                    command = list(self.bridge_command) if self.bridge_command is not None else None
                    if command is not None and session_runtime is not None and "--runtime-dir" in command:
                        idx = command.index("--runtime-dir")
                        command[idx + 1] = str(session_runtime)
                    bridge = Bridge(command, session_runtime)
                    bridge.wait_ready()
                    bridge.send("set_framing", {"preset": self.framing_preset}, reply=False)
                    bridge.send("set_auto_lock", {"enable": int(self.auto_lock)}, reply=False)
                    if self.eis_enabled:
                        bridge.send("set_eis", {"enable": 1}, reply=False)
                    if not self.eco_mode:
                        bridge.send("set_eco_mode", {"enable": 0}, reply=False)
                    if self.gesture_record_enabled:
                        bridge.send("set_gesture_record", {"enable": 1}, reply=False)
                    for setting, field, command, choices in ISP_OPTIONS.values():
                        value = self.iq_settings[setting]
                        if value != ISP_DEFAULTS[setting]:
                            bridge.send(command, {field: value if choices else int(value)}, reply=False)
                previous = self.gimbal.snapshot()
                controller = self._controller(port, bridge, previous["epoch"] + 1)
                if bridge is not None:
                    bridge.motion_context = controller.media_motion_context
                controller.set_follow_profile(previous["follow_profile"])
                if self.start_worker and not self.no_gimbal:
                    controller.start()
            except BaseException as exc:
                try:
                    if controller:
                        controller.quiesce()
                    if bridge:
                        bridge.close()
                finally:
                    if port:
                        port.close()
                if isinstance(exc, (OSError, RuntimeError, ValueError, subprocess.SubprocessError)):
                    raise ControlError(503, "could not start live media and gimbal") from exc
                raise
            self.bridge, self.gimbal = bridge, controller
            self.live_barrier_ns = time.perf_counter_ns()
            self.live_state = "LIVE"
            return self.status()

    def stop_live(self):
        with self.lifecycle:
            if self.live_state == "STANDBY":
                return self.status()
            self.stop_requested = True
            errors = []
            try:
                self.gimbal.disarm("live stopped")
                ack, cancel_err = self.cancel()
                if not ack and cancel_err:
                    errors.append(f"cancel: {cancel_err}")
                try:
                    self.record(False)
                except ControlError as exc:
                    errors.append(f"record_stop: {exc}")
            finally:
                try:
                    self.gimbal.quiesce("live stopped")
                    # Drain already-queued final preset snapshots before closing bridge (bounded 2 s).
                    if self.preset_shots is not None and self.preset_saver is not None:
                        drain_deadline = time.monotonic() + 2.0
                        while self.preset_shots and time.monotonic() < drain_deadline:
                            time.sleep(0.02)
                    if self.bridge:
                        rc = self.bridge.close()
                        if rc not in (0, None):
                            errors.append(f"bridge_exit={rc}")
                finally:
                    try:
                        self.gimbal.close()
                    finally:
                        self.bridge = None
                        self.mock_hw_isp_values.clear()
                        self.mock_hw_isp_writes = False
                        with self.record_state_lock:
                            self.record_started = None
                            self.record_sample = None
                        self.last_stop_mono = time.monotonic()
                        self.last_stop_error = "; ".join(errors) if errors else None
                        self.live_state = "STANDBY"
                        self.stop_requested = False
            result = self.status()
            result["clean_shutdown"] = self.last_stop_error is None
            if self.last_stop_error:
                result["stop_error"] = self.last_stop_error
            return result

    def _mock_tracks(self, feedback, age):
        # Model scene motion in the same upright camera coordinates as the servo.
        dx = NOMINAL_FOCAL_PX * math.radians(feedback.mtr_yaw) / 640 if feedback else 0
        dy = NOMINAL_FOCAL_PX * math.radians(feedback.mtr_pitch) / 360 if feedback else 0
        tracks = []
        for ident, center, offset, top in ((7, 0.42, 0.0, 0.2), (12, 0.72, 1.5, 0.27)):
            x = center + 0.055 * math.sin(age * 0.6 + offset) - dx
            tracks.append(dict(track_id=ident, score=0.97 if ident == 7 else 0.89,
                               x1=x - 0.095, y1=top - dy, x2=x + 0.095, y2=0.87 - dy))
        return tracks

    def _mock_observation(self, now, feedback):
        frame = now // MOCK_FRAME_NS
        with self.mock_lock:
            subject, generation = self.subject_id, self.subject_generation
            preset = self.framing_preset
            key = (frame, generation, subject, preset)
            if key == self.mock_key:
                return self.mock_sample
            if self.mock_key is None or self.mock_key[1:] != key[1:]:
                self.mock_active = False
            tracks = self._mock_tracks(feedback, frame * MOCK_FRAME_NS / 1e9 - self.start)
            selected = next((track for track in tracks if track["track_id"] == subject), None)
            framing = framing_telemetry(preset)
            framing["source"] = "eye_midpoint"
            servo = servo_telemetry()
            if selected:
                x, y = (selected["x1"] + selected["x2"]) / 2, selected["y1"] + 0.10
                framing["anchor"] = [x, y]
                face = {"left_eye": (x - 0.012, y), "right_eye": (x + 0.012, y), "nose": (x, y + 0.025)}
                framing["face_points"] = {name: [max(0.0, min(1.0, value)) for value in point]
                                          for name, point in face.items()}
                if selected["y1"] < 0.08 and y < 0.50:
                    framing["reference_y"] += min(0.06, (0.08 - selected["y1"]) * 0.75)
                ref_x, ref_y = framing["reference_x"], framing["reference_y"]
                yaw = math.degrees(math.atan2(x * 640 - 320, NOMINAL_FOCAL_PX)
                                   - math.atan2(ref_x * 640 - 320, NOMINAL_FOCAL_PX))
                pitch = math.degrees(math.atan2(ref_y * 360 - 180, NOMINAL_FOCAL_PX)
                                     - math.atan2(y * 360 - 180, NOMINAL_FOCAL_PX))
                magnitude = math.hypot(yaw, pitch)
                self.mock_active = magnitude > 0.8 if self.mock_active else magnitude >= 1.8
                if self.mock_active:
                    yaw_rate = math.copysign(math.floor(abs(yaw * 22) + 0.5), yaw) / 10
                    pitch_rate = math.copysign(math.floor(abs(pitch * 20) + 0.5), pitch) / 10
                    servo = servo_telemetry("active", yaw, pitch, max(-6, min(6, yaw_rate)),
                                            max(-6, min(6, pitch_rate)))
                else:
                    servo = servo_telemetry("in_deadzone", yaw, pitch)
            else:
                self.mock_active = False
            camera = dict(width=640, height=360, capture_fps=30, frame_id=frame,
                          frame_pts_ns=frame * MOCK_FRAME_NS, fresh=True)
            self.mock_key = key
            self.mock_sample = (camera, tracks, subject if selected else None, framing, servo)
            return self.mock_sample

    def _set_subject_binding(self, subject, epoch=None, *, advance=False):
        with self.subject_binding_lock:
            self.subject_id, self.subject_epoch = subject, epoch
            if advance:
                self.subject_generation += 1
            return self.subject_generation

    def _matches_subject(self, bridge, latest, visible):
        # FOLLOW calls this under the gimbal lock. Binding updates have their own lock.
        subject, epoch = latest.get("subject_id"), latest.get("subject_epoch")
        with self.subject_binding_lock:
            if subject is None or self.subject_id is None or self.subject_epoch is None or epoch != self.subject_epoch:
                return False
            if subject == self.subject_id:
                return True
            # Only a validated bridge rebind can report a different visible ID in the selected epoch.
            if (visible and type(subject) is int and subject > 0 and latest.get("tracking_state") == "locked"
                    and bridge is self.bridge and latest is bridge.latest):
                self.subject_id = subject
                return True
            return False

    def _follow_plan(self, bridge, now, feedback, *, guarded=False):
        if bridge:
            for _ in range(2):
                latest = bridge.latest
                camera = latest.get("camera", {})
                servo = latest.get("servo", {})
                subject = latest.get("subject_id")
                if not fresh_frame(camera, now):
                    return None
                if latest.get("tracking_state") == "searching" or servo.get("status") == "searching":
                    if self._matches_subject(bridge, latest, False):
                        return (0.0, 0.0)
                    if latest is not bridge.latest:
                        continue
                    return None
                visible = (bool(latest.get("framing", {}).get("anchor"))
                           and sum(track.get("track_id") == subject for track in latest.get("tracks", [])) == 1)
                if visible and self._matches_subject(bridge, latest, visible):
                    break
                if latest is not bridge.latest:
                    continue
                return None
            else:
                return None
        else:
            camera, _, subject, _, servo = self._mock_observation(now, feedback)
        if (subject is None or not fresh_frame(camera, now)
                or servo.get("calibration_id") != CALIBRATION_ID):
            return None
        if servo.get("status") == "in_deadzone":
            return (0.0, 0.0)
        if servo.get("status") != "active":
            return None
        rates = servo.get("planned_yaw_dps"), servo.get("planned_pitch_dps")
        if not all(type(rate) is int or type(rate) is float and math.isfinite(rate) for rate in rates):
            return None
        if not bridge or not guarded or not any(rates):
            return rates
        with self.subject_binding_lock:
            binding = subject, latest.get("subject_epoch"), self.subject_generation

        def valid(write_now):
            return (bridge is self.bridge and bridge.latest is latest
                    and binding == (self.subject_id, self.subject_epoch, self.subject_generation)
                    and latest.get("tracking_state") == "locked" and fresh_frame(camera, write_now))

        @contextmanager
        def guard():
            # Selection takes subject_lock before the controller lock. Only take
            # the binding lock here, with telemetry publication serialized by condition.
            with bridge.condition, self.subject_binding_lock:
                yield valid

        return (*rates, guard)

    def _system(self, bridge):
        pid = bridge.process.pid if bridge else None
        with self.system_lock:
            now = time.monotonic()
            cached = self.system_cache
            if cached is not None and cached[0] == pid and now < cached[1]:
                return dict(cached[2])
            stats = self._read_system(pid)
            self.system_cache = (pid, now + 1.0, stats)
            return dict(stats)

    def _read_system(self, pid):
        path = self.record_dir or WEB
        try:
            free = shutil.disk_usage(path).free // (1024 * 1024)
        except OSError:
            free = None
        stats = dict(fd=None, rss_kib=None, temp_c=None, disk_mib=free)
        if pid is not None:
            proc = Path("/proc") / str(pid)
            try:
                stats["fd"] = sum(1 for _ in (proc / "fd").iterdir())
                rss = next(row for row in (proc / "status").read_text().splitlines() if row.startswith("VmRSS:"))
                stats["rss_kib"] = int(rss.split()[1])
            except (OSError, StopIteration, ValueError):
                pass
            try:
                zones = Path("/sys/class/thermal").glob("thermal_zone*/temp")
                stats["temp_c"] = max((int(zone.read_text()) / 1000 for zone in zones), default=None)
            except (OSError, ValueError):
                pass
        return stats

    def telemetry(self):
        now = time.perf_counter_ns()
        live_state, bridge, controller = self.live_state, self.bridge, self.gimbal
        connected = live_state == "LIVE" and bool(bridge and bridge.connected())
        preset, auto_lock = self.framing_preset, self.auto_lock
        framing = framing_telemetry(preset, rotated=self.mode == "x5")
        servo = servo_telemetry()
        tracking_state = "observing"
        eis = dict(enabled=self.eis_enabled, dx_px=0.0, dy_px=0.0, retain_w=1.0)
        gesture = dict(enabled=self.gesture_record_enabled, cue="idle")
        bpu = dict(power_mode="active_30hz", eco_mode=self.eco_mode,
                   power_tier="standby" if live_state == "STANDBY" else "active",
                   thermal_state="normal", soc_temp_c=None, cpu_freq_khz=None, bpu_ratio=None,
                   target_bpu_hz=30 if live_state == "LIVE" and self.mode == "mock" else 0)
        iq = dict(self.iq_settings, **HW_ISP_STATUS, luma_p10=None, luma_p50=None, luma_p90=None,
                  highlight_clip_pct=None, shadow_clip_pct=None, face_luma=None,
                  wb_cb_err=None, wb_cr_err=None, wb_cast=None, ae_ev_bias=None,
                  ae_shutter_ms=None, ae_gain=None)
        started = self.record_started
        if live_state == "STANDBY":
            camera, tracks, subject, sharpness = {"fresh": False}, [], None, {}
            record = {"active": False}
        elif self.mode == "x5":
            latest = bridge.latest if connected else {}
            camera = dict(latest.get("camera", {}))
            frame_now = time.perf_counter_ns()
            camera["fresh"] = bool(fresh_frame(camera, frame_now))
            if type(camera.get("frame_pts_ns")) is int:
                camera["frame_age_ms"] = round((frame_now - camera["frame_pts_ns"]) / 1e6, 1)
            tracks = latest.get("tracks", []) if camera.get("fresh") else []
            bpu.update(latest.get("bpu", {}))
            eis.update(latest.get("eis", {}))
            gesture.update(latest.get("gesture", {}))
            tracking_state = latest.get("tracking_state", "observing")
            record = latest.get("record", {"active": False})
            with self.record_state_lock:
                if (connected and bridge is self.bridge and latest is bridge.latest and not self.stop_requested
                        and latest is not self.record_sample and type(record.get("active")) is bool
                        and "record" in latest):
                    if record["active"] and self.record_started is None:
                        self.record_started = time.monotonic()
                    elif not record["active"]:
                        self.record_started = None
                    self.record_sample = latest
                started = self.record_started
            reported_subject = latest.get("subject_id")
            with self.subject_lock:
                visible = sum(track.get("track_id") == reported_subject for track in tracks) == 1
                manual = camera["fresh"] and self._matches_subject(bridge, latest, visible)
                searching = (tracking_state == "searching" and latest.get("servo", {}).get("status") == "searching")
                # Expose the automatic composition lock without installing a manual follow epoch.
                automatic = auto_lock and camera["fresh"] and camera["frame_pts_ns"] > self.subject_barrier
                subject = reported_subject if (manual or automatic) and (visible or searching) else None
            if subject is not None:
                reported = latest.get("framing", {})
                framing.update({name: reported[name] for name in ("anchor", "source", "face_points") if name in reported})
                if reported.get("preset") == preset:
                    framing.update(reported)
            if manual and subject is not None:
                servo = latest.get("servo", servo)
            sharpness = latest.get("sharpness", {}) if camera.get("fresh") else {}
            if camera["fresh"]:
                iq.update(latest.get("iq", {}))
            for field in HW_ISP_STATUS:
                iq[field] = latest.get("iq", {}).get(field) is True
        else:
            age = time.monotonic() - self.start
            camera, tracks, subject, framing, servo = self._mock_observation(now, controller.feedback)
            tracking_state = "locked" if subject is not None else "observing"
            bpu.update(bpu_ms=14 + 0.7 * math.sin(age), enabled=True)
            sharpness = dict(laplacian_var=112 + 4 * math.sin(age), label="sharp")
            flicker = math.sin(age * 0.65)
            face = subject is not None
            iq.update(hw_ready=True, hw_writes_enabled=self.mock_hw_isp_writes,
                      luma_p10=0.11 + 0.01 * flicker, luma_p50=0.43 + 0.02 * flicker,
                      luma_p90=0.79 + 0.03 * flicker, highlight_clip_pct=1.2 + 0.3 * flicker,
                      shadow_clip_pct=0.5 - 0.15 * flicker, face_luma=0.52 + 0.02 * flicker if face else 0.0,
                      wb_cb_err=-2.6 + 0.5 * flicker, wb_cr_err=3.0 + 0.4 * flicker, wb_cast="warm",
                      ae_ev_bias=(0.26 if face and iq["face_priority_ae"] else 0.12) + 0.04 * flicker,
                      ae_shutter_ms=10.0, ae_gain=1.14 + 0.03 * flicker)
            record = dict(active=False, simulated=True)
        if live_state == "LIVE" and started is not None and (self.mode == "mock" or connected):
            record = {**record, "active": True, "elapsed_s": time.monotonic() - started}
        return dict(instance_id=self.instance_id, mode=self.mode, camera=camera, bpu=bpu, tracks=tracks, subject_id=subject,
                    tracking_state=tracking_state, eis=eis, gesture=gesture, iq=iq,
                    framing=framing, auto_lock=auto_lock, servo=servo, sharpness=sharpness, system=self._system(bridge),
                    gimbal=dict(controller.snapshot(), no_gimbal=self.no_gimbal), record=record, live_state=live_state,
                    standby_supported=True, bridge_connected=connected)

    def status(self):
        gimbal = self.gimbal.snapshot()
        bridge, live_state = self.bridge, self.live_state
        connected = live_state == "LIVE" and bool(bridge and bridge.connected())
        recording = (live_state == "LIVE" and (connected or self.mode == "mock")
                     and self.record_started is not None)
        return dict(instance_id=self.instance_id, mode=self.mode, uptime_s=time.monotonic() - self.start, recording=recording,
                    armed=gimbal["armed"], gimbal_state=gimbal["state"], epoch=gimbal["epoch"],
                    live_state=live_state, standby_supported=True, bridge_connected=connected)

    def select_subject(self, body, stamp):
        track_id = body.get("track_id")
        if "track_id" in body:
            if type(track_id) is not int or not 0 < track_id <= 2**53 - 1:
                raise ControlError(400, "track_id must be a positive integer")
            fields = {"track_id": track_id}
        else:
            x, y = body.get("x"), body.get("y")
            if not finite_unit(x) or not finite_unit(y):
                raise ControlError(400, "x and y must be normalized coordinates")
            fields = {"x": x, "y": y}
        with self.subject_lock:
            if self.live_state != "LIVE" or self.stop_requested:
                raise ControlError(409, "live media is in standby")
            if stamp <= self.live_barrier_ns:
                raise ControlError(409, "stale live session request")
            if stamp <= self.subject_barrier:
                raise ControlError(409, "stale subject selection")
            self.gimbal.cancel_follow(stamp)
            self.subject_barrier = stamp
            generation = self._set_subject_binding(None, advance=True)
            bridge = self.bridge
            if bridge:
                if not bridge.ready():
                    raise ControlError(503, "camera is unavailable")
                command_id = bridge.send("select", fields)
            else:
                _, tracks, _, _, _ = self._mock_observation(time.perf_counter_ns(), self.gimbal.feedback)
                matches = [track["track_id"] for track in tracks
                           if (track["track_id"] == track_id if track_id is not None else hit(track, x, y))]
                if len(matches) != 1:
                    raise ControlError(409, "no unique visible subject")
                self._set_subject_binding(matches[0])
                return {"subject_id": self.subject_id}
        result = bridge.wait(command_id)
        with self.subject_lock:
            if generation != self.subject_generation:
                raise ControlError(409, "subject selection was revoked")
            self._set_subject_binding(result["subject_id"], result["subject_epoch"])
            return {"subject_id": result["subject_id"]}

    def cancel(self):
        with self.subject_lock:
            now = time.perf_counter_ns()
            self.gimbal.cancel_follow(now)
            self.subject_barrier = now
            self._set_subject_binding(None, advance=True)
            bridge = self.bridge
            if bridge:
                try:
                    bridge.send("cancel", reply=False)
                except ControlError as exc:
                    return False, str(exc)
            return True, None

    def record(self, active, stamp=None):
        with self.record_lock:
            if active and (self.live_state != "LIVE" or self.stop_requested
                           or stamp is not None and stamp <= self.live_barrier_ns):
                raise ControlError(409, "live media is in standby or the session has changed")
            bridge = self.bridge
            if bridge:
                ident = bridge.send("record_start" if active else "record_stop")
                result = bridge.wait(ident, timeout=5)
                with self.record_state_lock:
                    if result["recording"]:
                        if self.record_started is None:
                            self.record_started = time.monotonic()
                    else:
                        self.record_started = None
                    self.record_sample = bridge.latest
                return {key: value for key, value in result.items()
                        if key not in ("type", "id", "ok", "subject_epoch")}
            if active and self.record_started is None:
                self.record_started = time.monotonic()
            if not active:
                self.record_started = None
            return dict(recording=active, simulated=True)

    def recordings(self):
        if self.live_state != "LIVE" or self.record_dir is None:
            return []
        items = []
        try:
            for path in self.record_dir.iterdir():
                if path.suffix != ".h264":
                    continue
                try:
                    info = path.lstat()
                except OSError:
                    continue
                if stat.S_ISREG(info.st_mode):
                    items.append(dict(name=path.name, bytes=info.st_size, mtime_s=info.st_mtime))
        except OSError:
            return []
        return sorted(items, key=lambda item: (item["mtime_s"], item["name"]), reverse=True)[:20]

    def _mock_image(self):
        _, tracks, _, _, _ = self._mock_observation(time.perf_counter_ns(), self.gimbal.feedback)
        return [(int(t["x1"] * 640), int(t["y1"] * 360), int(t["x2"] * 640), int(t["y2"] * 360))
                for t in tracks]

    def jpeg(self):
        if self.live_state != "LIVE" or self.stop_requested:
            return None
        if self.mode == "x5":
            bridge = self.bridge
            return bridge.jpeg() if bridge else None
        try:
            from PIL import Image, ImageDraw
        except ImportError:
            try:
                import cv2
                import numpy as np  # Supplied with the optional cv2 installation.
            except ImportError:
                return None
            image = np.full((360, 640, 3), (40, 32, 27), dtype=np.uint8)
            for x1, y1, x2, y2 in self._mock_image():
                cv2.rectangle(image, (x1, y1), (x2, y2), (79, 104, 105), -1)
            ok, encoded = cv2.imencode(".jpg", image)
            return encoded.tobytes() if ok else None
        image = Image.new("RGB", (640, 360), "#1b2028")
        draw = ImageDraw.Draw(image)
        draw.rectangle((0, 285, 640, 360), fill="#292e35")
        for box in self._mock_image():
            draw.rounded_rectangle(box, radius=23, fill="#69684f")
        with io.BytesIO() as output:
            image.save(output, "JPEG", quality=80)
            return output.getvalue()

    def snapshot(self):
        if self.live_state != "LIVE" or self.stop_requested:
            raise ControlError(409, "live media is in standby")
        jpeg = self.jpeg()
        if jpeg:
            return "image/jpeg", jpeg
        if self.mode == "x5":
            raise ControlError(503, "waiting for a live JPEG frame")
        shapes = "".join(f'<rect x="{x1}" y="{y1}" width="{x2-x1}" height="{y2-y1}" rx="23" fill="#69684f"/>'
                         for x1, y1, x2, y2 in self._mock_image())
        return "image/svg+xml", ('<svg xmlns="http://www.w3.org/2000/svg" width="640" height="360" '
                                 'viewBox="0 0 640 360"><title>Offline mock snapshot</title>'
                                 '<path fill="#1b2028" d="M0 0h640v360H0z"/>'
                                 '<path fill="#292e35" d="M0 285h640v75H0z"/>' + shapes + '</svg>').encode()

    @staticmethod
    def _write_preset_file(path, data):
        temp_path = None
        try:
            with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as temp:
                temp_path = Path(temp.name)
                temp.write(data)
            temp_path.replace(path)
        finally:
            if temp_path is not None:
                temp_path.unlink(missing_ok=True)

    def _save_preset_shots(self):
        instance = uuid4().hex
        previous_run, previous_jpeg_ns = None, -1
        while not self.preset_saver_stop.is_set():
            try:
                controller, run_id, mode, index, yaw, pitch, settled_ns = self.preset_shots.popleft()
            except IndexError:
                self.preset_saver_stop.wait(0.02)
                continue
            if controller is not self.gimbal or self.live_state != "LIVE":
                continue
            try:
                if self.mode == "x5":
                    run = (controller, run_id)
                    if run != previous_run:
                        previous_run, previous_jpeg_ns = run, -1
                    bridge = self.bridge
                    sample = bridge.preset_jpeg(settled_ns, previous_jpeg_ns) if bridge else None
                    while (sample is None and bridge is not None and bridge is self.bridge
                           and not self.stop_requested
                           and time.perf_counter_ns() - settled_ns < PRESET_JPEG_WINDOW_NS):
                        if self.preset_saver_stop.wait(0.02):
                            break
                        sample = bridge.preset_jpeg(settled_ns, previous_jpeg_ns)
                    if sample is None:
                        raise ControlError(503, "no verified JPEG near preset waypoint")
                    jpeg_ns, data = sample
                    mime = "image/jpeg"
                elif not self.stop_requested:
                    mime, data = self.snapshot()
                else:
                    continue
                if controller is not self.gimbal or self.live_state != "LIVE":
                    continue
                directory = self.record_dir / f"{mode}-{instance}-{run_id}"
                directory.mkdir(parents=True, exist_ok=True)
                manifest_path = directory / "manifest.json"
                try:
                    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
                except FileNotFoundError:
                    manifest = dict(mode=mode, shots=[], created_s=time.time(), angles_deg=[])
                extension = ".jpg" if mime == "image/jpeg" else ".svg"
                shot = directory / f"shot_{index:03d}{extension}"
                self._write_preset_file(shot, data)
                manifest["shots"].append(shot.name)
                manifest["angles_deg"].append(dict(yaw=yaw, pitch=pitch))
                try:
                    self._write_preset_file(manifest_path, (json.dumps(manifest, indent=2) + "\n").encode())
                except OSError:
                    shot.unlink(missing_ok=True)
                    raise
                if self.mode == "x5":
                    previous_jpeg_ns = jpeg_ns
            except (OSError, ControlError, ValueError, KeyError, TypeError, AttributeError) as exc:
                print(f"Studio preset {run_id}, shot {index}: {exc}", file=sys.stderr)

    def control_hw_isp(self, command, body, stamp):
        if command == "set_hw_isp_enable":
            if set(body) != {"enable"} or type(body["enable"]) is not bool:
                raise ControlError(400, "enable must be a boolean")
            fields = {"enable": int(body["enable"])}
        elif command == "set_hw_isp_param":
            param, value = body.get("param"), body.get("value")
            if (set(body) != {"param", "value"} or type(param) is not str or param not in HW_ISP_PARAMS
                    or type(value) not in (float, int)):
                raise ControlError(400, "invalid hardware ISP parameter or value")
            try:
                value = float(value)
            except OverflowError:
                raise ControlError(400, "value must be finite") from None
            if not math.isfinite(value):
                raise ControlError(400, "value must be finite")
            fields = {"param": param, "value": value}
        else:
            if body:
                raise ControlError(400, "reset expects an empty object")
            fields = {}

        with self.lifecycle:
            if self.closed or self.live_state != "LIVE" or self.stop_requested:
                raise ControlError(409, "hardware ISP requires a live session")
            if stamp <= self.live_barrier_ns:
                raise ControlError(409, "stale live session request")
            mode, bridge = self.mode, self.bridge
            if mode == "x5" and (not bridge or not bridge.connected()):
                raise ControlError(503, "media bridge unavailable")
            if mode != "x5":
                if command == "set_hw_isp_param":
                    if not self.mock_hw_isp_writes:
                        raise ControlError(409, "hardware ISP writes disabled")
                    if param == "sharpness":
                        raise ControlError(409, "hardware ISP parameter unsupported")
                    self.mock_hw_isp_values[param] = max(0.0, min(1.999, value))
                elif fields.get("enable"):
                    self.mock_hw_isp_writes = True
                else:
                    self.mock_hw_isp_values.clear()
                    self.mock_hw_isp_writes = False
                return dict(HW_ISP_STATUS, hw_ready=True, hw_writes_enabled=self.mock_hw_isp_writes)
            ident = bridge.send(command, fields)
        # Never hold self.lifecycle while waiting for the bridge ACK (E-STOP needs it).
        result = bridge.wait(ident)
        return {field: result.get(field) is True for field in HW_ISP_STATUS}

    def post(self, path, body, stamp):
        if path == "/api/live/start":
            return self.start_live()
        if path == "/api/live/stop":
            return self.stop_live()
        if path == "/api/subject/select":
            return self.select_subject(body, stamp)
        if path in ("/api/record/start", "/api/record/stop"):
            return self.record(path.endswith("/start"), stamp)
        if path in HW_ISP_COMMANDS:
            return self.control_hw_isp(HW_ISP_COMMANDS[path], body, stamp)
        with self.lifecycle:
            return self.control(path, body, stamp)

    def control(self, path, body, stamp):
        if path in LIVE_GIMBAL_PATHS:
            if self.no_gimbal:
                raise ControlError(403, "gimbal disabled (--no-gimbal)")
            if self.live_state != "LIVE":
                raise ControlError(403, "live media is in standby")
            if stamp <= self.live_barrier_ns:
                raise ControlError(409, "stale live session request")
        if path == "/api/gimbal/arm":
            self.gimbal.arm(body.get("confirm"), stamp, body.get("epoch"))
        elif path in ("/api/gimbal/disarm", "/api/gimbal/estop", "/api/subject/cancel"):
            self.gimbal.disarm({"/api/gimbal/disarm": "disarmed", "/api/gimbal/estop": "emergency stop",
                                "/api/subject/cancel": "subject cancelled"}[path])
            if path != "/api/gimbal/disarm":
                ack, cancel_error = self.cancel()
                reply = {"subject_id": None, "cancel_acknowledged": ack, **self.status()}
                if cancel_error:
                    reply["cancel_error"] = cancel_error
                return reply
            return self.status()
        elif path == "/api/gimbal/jog":
            epoch, sequence = body.get("epoch"), body.get("sequence")
            if any(value is not None and (type(value) is not int or value < 0) for value in (epoch, sequence)):
                if not self.gimbal.snapshot()["armed"]:
                    raise ControlError(403, "bench control is not armed")
                raise ControlError(400, "epoch and sequence must be nonnegative integers")
            yaw, pitch = self.gimbal.jog(body.get("yaw_dps"), body.get("pitch_dps"),
                                         received_ns=stamp, epoch=epoch, sequence=sequence)
            return {"yaw_dps": yaw, "pitch_dps": pitch, **self.status()}
        elif path == "/api/gimbal/recenter":
            self.gimbal.recenter(stamp, body.get("epoch"))
        elif path == "/api/gimbal/follow":
            with self.subject_lock:
                if body.get("enable") is True and stamp <= self.subject_barrier:
                    raise ControlError(409, "stale follow request")
                self.gimbal.follow(body.get("enable"), epoch=body.get("epoch"),
                                   sequence=body.get("sequence"), received_ns=stamp)
            if body.get("enable"):
                self._hint_motion_power("follow")
        elif path == "/api/gimbal/preset":
            parameters = {name: body[name] for name in ("action", "shots", "start_yaw", "end_yaw", "pitch",
                                                         "duration_s", "interval_s") if name in body}
            self.gimbal.preset(body.get("enable"), epoch=body.get("epoch"), sequence=body.get("sequence"),
                               received_ns=stamp, **parameters)
            if body.get("enable"):
                self._hint_motion_power("preset")
            if body["enable"] and self.preset_shots is not None and self.preset_saver is None:
                saver = threading.Thread(target=self._save_preset_shots, name="studio-preset-saver")
                try:
                    saver.start()
                except RuntimeError as exc:
                    self.gimbal.disarm("preset saver unavailable")
                    raise ControlError(503, "could not start preset snapshot saver") from exc
                self.preset_saver = saver
        elif path == "/api/framing/preset":
            if self.live_state == "LIVE":
                if stamp <= self.live_barrier_ns:
                    raise ControlError(409, "stale live session request")
                if "epoch" in body and body.get("epoch") != self.gimbal.snapshot()["epoch"]:
                    raise ControlError(409, "stale framing epoch")
                if self.gimbal.snapshot()["state"] == "FOLLOW" and body.get("epoch") is None:
                    raise ControlError(409, "framing change during follow requires current epoch")
            preset = body.get("preset")
            if not isinstance(preset, str) or preset not in FRAMING_REFERENCES:
                raise ControlError(400, "invalid framing preset")
            if self.live_state == "LIVE" and self.mode == "x5" and self.bridge:
                self.bridge.send("set_framing", {"preset": preset}, reply=False)
            self.framing_preset = preset
            return {"preset": preset}
        elif path == "/api/subject/auto_lock":
            if self.live_state == "LIVE" and stamp <= self.live_barrier_ns:
                raise ControlError(409, "stale live session request")
            enable = body.get("enable")
            if type(enable) is not bool:
                raise ControlError(400, "enable must be a boolean")
            if self.live_state == "LIVE" and self.mode == "x5" and self.bridge:
                self.bridge.send("set_auto_lock", {"enable": int(enable)}, reply=False)
            self.auto_lock = enable
            return {"auto_lock": enable}
        elif path in MEDIA_OPTIONS:
            if self.live_state == "LIVE" and stamp <= self.live_barrier_ns:
                raise ControlError(409, "stale live session request")
            enable = body.get("enable")
            if type(enable) is not bool:
                raise ControlError(400, "enable must be a boolean")
            setting, command = MEDIA_OPTIONS[path]
            if self.live_state == "LIVE" and self.mode == "x5" and self.bridge:
                self.bridge.send(command, {"enable": int(enable)}, reply=False)
            setattr(self, setting, enable)
            return {setting: enable}
        elif path in ISP_OPTIONS:
            setting, field, command, choices = ISP_OPTIONS[path]
            value = body.get(field)
            valid = type(value) is str and value in choices if choices else type(value) is bool
            if set(body) != {field} or not valid:
                raise ControlError(400, f"invalid ISP {field}")
            if self.live_state == "LIVE":
                if stamp <= self.live_barrier_ns:
                    raise ControlError(409, "stale live session request")
                if self.mode == "x5" and self.bridge:
                    self.bridge.send(command, {field: value if choices else int(value)}, reply=False)
            self.iq_settings[setting] = value
            return {setting: value}
        elif path == "/api/gimbal/profile":
            if self.live_state == "LIVE":
                if stamp <= self.live_barrier_ns:
                    raise ControlError(409, "stale live session request")
                if "epoch" in body and body.get("epoch") != self.gimbal.snapshot()["epoch"]:
                    raise ControlError(409, "stale profile epoch")
                if self.gimbal.snapshot()["state"] == "FOLLOW" and body.get("epoch") is None:
                    raise ControlError(409, "profile change during follow requires current epoch")
            self.gimbal.set_follow_profile(body.get("profile"))
            return {"follow_profile": self.gimbal.snapshot()["follow_profile"]}
        else:
            raise ControlError(404, "unknown endpoint")
        return self.status()

    def _hint_motion_power(self, mode):
        if self.bridge is not None:
            try:
                self.bridge.send("motion_power_hint", {"mode": mode}, reply=False)
            except ControlError:
                pass

    def close(self):
        try:
            with self.lifecycle:
                self.closed = True
                self.stop_live()
        finally:
            self.preset_saver_stop.set()
            if self.preset_saver is not None:
                self.preset_saver.join()


class StudioHandler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(3)

    def log_message(self, *_args):
        pass

    def _headers(self, content_type):
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; img-src 'self' blob:; frame-ancestors 'none'; object-src 'none'")

    def _send(self, status, content_type, data):
        self.send_response(status)
        self._headers(content_type)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _json(self, status, data):
        self._send(status, "application/json; charset=utf-8", json.dumps(data, allow_nan=False).encode())

    def _check_origin(self):
        host = self.headers.get("Host", "").lower()
        port = self.server.server_port
        accepted = {f"127.0.0.1:{port}", f"localhost:{port}"}
        if port == 80:
            accepted.update(("127.0.0.1", "localhost"))
        origin = self.headers.get("Origin")
        fetch_site = self.headers.get("Sec-Fetch-Site")
        if (host not in accepted
                or (origin is not None and origin.lower() != f"http://{host}")
                or (fetch_site is not None and fetch_site.lower() not in ("same-origin", "none"))):
            raise ControlError(403, "Pocket Studio requires a local same-origin request")

    def _stream(self, studio):
        if not self.server.streams.acquire(blocking=False):
            raise ControlError(503, "MJPEG stream capacity reached")
        try:
            controller = studio.gimbal
            bridge = studio.bridge if studio.mode == "x5" else None
            entry = bridge.wait_jpeg(0, controller.stopping) if bridge else None
            frame = entry[2] if entry else (studio.jpeg() if not bridge else None)
            if not frame:
                raise ControlError(503, "MJPEG unavailable; use the Canvas preview")
            self.send_response(200)
            self._headers("multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            while frame is not None and not controller.stopping.is_set():
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                 + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")
                if bridge:
                    entry = bridge.wait_jpeg(entry[0], controller.stopping)
                    frame = entry[2] if entry else None
                else:
                    if controller.stopping.wait(0.10):
                        break
                    frame = studio.jpeg()
            self.wfile.write(b"--frame--\r\n")
        finally:
            self.server.streams.release()

    def do_GET(self):
        try:
            self._check_origin()
            path = urlsplit(self.path).path
            studio = self.server.studio
            if path in STATIC:
                file, content_type = STATIC[path]
                self._send(200, content_type + "; charset=utf-8", (WEB / file).read_bytes())
            elif path == "/api/status":
                self._json(200, studio.status())
            elif path == "/api/telemetry":
                self._json(200, studio.telemetry())
            elif path == "/api/milestones":
                self._json(200, MILESTONES)
            elif path == "/api/recordings":
                self._json(200, studio.recordings())
            elif path == "/api/stream.mjpg":
                self._stream(studio)
            elif path == "/api/snapshot":
                content_type, data = studio.snapshot()
                self._send(200, content_type, data)
            else:
                raise ControlError(404, "unknown endpoint")
        except ControlError as exc:
            self._json(exc.status, {"error": str(exc)})
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass
        except Exception:
            self._json(500, {"error": "internal server error"})

    def do_POST(self):
        stamp = time.perf_counter_ns()
        try:
            self._check_origin()
            path = urlsplit(self.path).path
            studio = self.server.studio
            raw_len = self.headers.get("Content-Length", "0")
            try:
                peek_len = int(raw_len)
            except ValueError:
                peek_len = -1
            if 0 < peek_len <= 4096:
                raw_body = self.rfile.read(peek_len)
            else:
                raw_body = b""
            if path in LIVE_GIMBAL_PATHS:
                if studio.no_gimbal:
                    raise ControlError(403, "gimbal disabled (--no-gimbal)")
                if studio.live_state == "STANDBY":
                    raise ControlError(403, "live media is in standby")
            if path == "/api/record/start" and studio.live_state == "STANDBY":
                raise ControlError(409, "live media is in standby")
            if path == "/api/gimbal/jog" and not studio.gimbal.snapshot()["armed"]:
                raise ControlError(403, "bench control is not armed")
            length = peek_len
            if not 0 <= length <= 4096:
                raise ControlError(400, "invalid JSON body length")
            if path in HW_ISP_COMMANDS and not length:
                raise ControlError(400, "expected a JSON object")
            if length and self.headers.get_content_type() != "application/json":
                raise ControlError(415, "expected application/json")
            hook = unique_isp_object if path in ISP_OPTIONS or path in HW_ISP_COMMANDS else None
            body = json.loads(raw_body, object_pairs_hook=hook) if length else {}
            if not isinstance(body, dict):
                raise ControlError(400, "expected a JSON object")
            self._json(200, studio.post(path, body, stamp))
        except ControlError as exc:
            self._json(exc.status, {"error": str(exc)})
        except (ValueError, RecursionError):
            self._json(400, {"error": "invalid JSON request"})
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass
        except Exception:
            self._json(500, {"error": "internal server error"})


class StudioServer(ThreadingHTTPServer):
    def __init__(self, port, studio=None):
        self.studio = studio
        self.streams = threading.BoundedSemaphore(4)
        super().__init__(("127.0.0.1", port), StudioHandler)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--mode", choices=("mock", "x5"), default="mock")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--bridge", type=Path)
    parser.add_argument("--record-dir", type=Path)
    parser.add_argument("--model", type=Path)
    parser.add_argument("--detector-mode", choices=("pose", "detect"))
    parser.add_argument("--no-bpu", action="store_true")
    parser.add_argument("--no-gimbal", action="store_true", help="run X5 live media without opening the gimbal UART")
    parser.add_argument("--standby", action="store_true", help="serve the website without opening live hardware")
    args = parser.parse_args(argv)
    if args.mode == "x5" and (not sys.platform.startswith("linux") or not args.bridge or not args.record_dir):
        parser.error("X5 mode requires Linux, --bridge and --record-dir")

    def stop(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    try:
        with StudioServer(args.port) as server, tempfile.TemporaryDirectory(prefix="pocket-studio-") as directory:
            command = None
            runtime = Path(directory)
            record_dir = args.record_dir.resolve() if args.record_dir else None
            if args.mode == "x5":
                command = [str(args.bridge.resolve()), "--runtime-dir", directory, "--record-dir", str(record_dir)]
                if args.no_bpu:
                    command.append("--no-bpu")
                if args.detector_mode:
                    command.extend(("--detector-mode", args.detector_mode))
                if args.model:
                    command.extend(("--model", str(args.model.resolve())))
            server.studio = Studio(mode=args.mode, record_dir=record_dir, standby=args.standby,
                                   bridge_command=command, runtime=runtime, no_gimbal=args.no_gimbal)
            try:
                print(f"Pocket Studio ({args.mode}) http://localhost:{server.server_port}", flush=True)
                server.serve_forever()
            finally:
                server.studio.close()
            if server.studio.last_stop_error:
                print(f"Pocket Studio shutdown warning: {server.studio.last_stop_error}", file=sys.stderr)
                return 1
    except KeyboardInterrupt:
        return 0
    except (ControlError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
        print(f"Pocket Studio: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
