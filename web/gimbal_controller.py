"""Local XF(A5) bench control and its hardware-free simulation."""

import binascii
from collections import deque
from contextlib import nullcontext
from dataclasses import asdict, dataclass
import math
import os
from pathlib import Path
import select
import struct
import subprocess
import threading
import time


YAW_LIMIT, PITCH_LIMIT = 65.0, 35.0
HARD_LIMIT_MARGIN_DEG = 5.0
MAX_RATE = 14.0
FOLLOW_RATE = 10.0
FOLLOW_PROFILES = {
    "cinema": (6.0, 22.0),
    "standard": (FOLLOW_RATE, 36.0),
    "sport": (14.0, 55.0),
}
FOLLOW_JERK_DEG_S3 = 360.0
SOFT_LIMIT_TAPER_DEG = 6.0
PERIOD_NS = 10_000_000
DEAD_MAN_NS = 400_000_000
FOLLOW_DEAD_MAN_NS = 800_000_000
FOLLOW_BRIDGE_HOLD_NS = 300_000_000
RECENTER_NS = 6_000_000_000
FEEDBACK_NS = 30_000_000
PRESET_YAW_LIMIT, PRESET_PITCH_LIMIT = 50.0, 25.0
PRESET_MAX_RATE = 6.0
PRESET_ACCEL = 22.0
PRESET_SETTLE_NS = 600_000_000
PRESET_TOL_DEG = 1.2
PRESET_PANO_TIMEOUT_NS = 45_000_000_000
PRESET_LAPSE_MAX_DURATION_S = 60.0
_DEFAULT_YAW = object()
PORT = "/dev/ttyS1"


class ControlError(ValueError):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


@dataclass(frozen=True)
class Feedback:
    cam_roll: float = 0.0
    cam_pitch: float = 0.0
    cam_yaw: float = 0.0
    mtr_pitch: float = 0.0
    mtr_yaw: float = 0.0
    mode: int = 4
    hw_err: int = 0
    upright: bool = True
    accepted: bool = True
    gyro_pitch_dps: float = 0.0
    gyro_yaw_dps: float = 0.0
    gyro_roll_dps: float = 0.0

    @property
    def safe(self):
        return self.upright and self.accepted and self.mode == 4 and self.hw_err == 0


def crc16(body):
    return binascii.crc_hqx(body, 0).to_bytes(2, "big")


def request_frame(yaw_dps=0.0, pitch_dps=0.0, *, lock_yaw=False):
    yaw = round(max(-MAX_RATE, min(MAX_RATE, yaw_dps)) * 10)
    pitch = round(max(-MAX_RATE, min(MAX_RATE, pitch_dps)) * 10)
    body = (b"\xa9\x5b\x00\x00" + struct.pack("<BhBhBh", 0x90, 0, 0x90, pitch,
                                               0x90 if lock_yaw or yaw or pitch else 0, yaw) + bytes(25))
    return body + crc16(body)


def decode_feedback(reply):
    if (len(reply) != 26 or reply[:3] != b"\xb5\x9a\x26"
            or crc16(reply[:-2]) != reply[-2:]):
        raise ValueError("invalid XF(A5) feedback")
    rate_pitch, rate_roll, rate_yaw, cam_roll, cam_pitch, cam_yaw, mtr_pitch, _, mtr_yaw = (
        struct.unpack_from("<9h", reply, 6))
    # XF(A5) V1.0.4 note 27 uses deci-degrees/sec for rates.
    return Feedback(cam_roll / 100, cam_pitch / 100, cam_yaw / 100,
                    mtr_pitch / 100, mtr_yaw / 100, (reply[4] >> 1) & 7, reply[3],
                    bool(reply[4] & 1), (reply[5] & 7) != 2,
                    gyro_pitch_dps=rate_pitch / 10, gyro_yaw_dps=rate_yaw / 10, gyro_roll_dps=rate_roll / 10)


class SerialPort:
    """Exclusive, raw 115200 8N1 UART. The control worker owns all I/O."""

    def __init__(self):
        import fcntl
        import termios

        if subprocess.run(["fuser", PORT], timeout=3, capture_output=True).returncode != 1:
            raise RuntimeError("could not verify UART1 is free")
        cmdline = Path("/proc/cmdline").read_text().split()
        if any(arg.split(",", 1)[0] == "console=ttyS1" for arg in cmdline):
            raise RuntimeError("UART1 is configured as a kernel console")
        getty = ["systemctl", "is-active", "--quiet", "serial-getty@ttyS1"]
        if subprocess.run(getty, timeout=3, capture_output=True).returncode != 3:
            raise RuntimeError("could not verify the UART1 serial getty is inactive")

        fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(fd, termios.TIOCEXCL)
            owners = subprocess.run(["fuser", PORT], timeout=3, capture_output=True, text=True)
            pids = owners.stdout.split()
            if owners.returncode != 0 or pids != [str(os.getpid())]:
                raise RuntimeError("UART1 ownership changed during open")
            settings = termios.tcgetattr(fd)
            settings[:6] = [0, 0, termios.CS8 | termios.CLOCAL | termios.CREAD, 0,
                            termios.B115200, termios.B115200]
            settings[6][termios.VMIN] = settings[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, settings)
            termios.tcflush(fd, termios.TCIOFLUSH)
        except BaseException:
            os.close(fd)
            raise
        self.fd = fd
        self._rx = bytearray()
        self._requests = deque()
        self.last_report_ns = None

    def write(self, frame, *, validate=None):
        ready = bool(select.select([self.fd], [], [], 0)[0])
        pending_reply = ready and bool(getattr(self, "_requests", ()))
        unexpected = ready and not pending_reply and os.read(self.fd, 256)
        if unexpected and frame != request_frame():
            raise OSError("unexpected UART bytes before request")
        if validate is not None:
            verdict = validate()
            if verdict is False:
                frame = request_frame()
            elif isinstance(verdict, (bytes, bytearray)):
                frame = bytes(verdict)
        if pending_reply:
            # A reply arriving during planning must be checked before any motion is committed.
            frame = request_frame(lock_yaw=frame[10] == 0x90)
        submitted_ns = time.perf_counter_ns()
        if os.write(self.fd, frame) != len(frame):
            raise OSError("short UART write")
        if hasattr(self, "_requests"):
            self._requests.append(submitted_ns)
        if unexpected:
            raise OSError("unexpected UART bytes before hold")
        return frame

    def read(self):
        now = time.perf_counter_ns()
        if self._requests and now - self._requests[0] >= FEEDBACK_NS:
            self._requests.clear()
            self._rx.clear()
            self.last_report_ns = None
            try:
                os.read(self.fd, 256)
            except BlockingIOError:
                pass
            raise OSError("UART feedback timeout")
        try:
            block = os.read(self.fd, 26 - len(self._rx))
        except BlockingIOError:
            return None
        if not block:
            return None
        if not self._requests:
            raise OSError("unexpected UART feedback")
        self._rx.extend(block)
        if len(self._rx) < 26:
            return None
        reply = bytes(self._rx)
        self._rx.clear()
        submitted_ns = self._requests.popleft()
        self.last_report_ns = submitted_ns
        return decode_feedback(reply)

    def close(self):
        os.close(self.fd)


class GimbalController:
    def __init__(self, port=None, clock=time.perf_counter_ns, live_ready=lambda: True,
                 follow_plan=lambda now, feedback: None, *, initial_epoch=0, follow_slew=False,
                 preset_shots=None, enable_jerk_limit=False):
        self.port, self.clock, self.live_ready = port, clock, live_ready
        self.follow_plan = follow_plan
        self.follow_guard = None
        self.follow_slew = follow_slew
        self.enable_jerk_limit = enable_jerk_limit
        self._clear_shape()
        self.follow_profile = "standard"
        self.follow_bridge_stale_since_ns = None
        self.boundary_hold = False
        self.soft_limit_pending = False
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.stopping = threading.Event()
        self.worker = None
        self.feedback = Feedback() if port is None else None
        self.feedback_ns = clock() if port is None else None
        self.state = "OBSERVE"
        self.epoch = initial_epoch
        self.barrier_ns = -1
        self.follow_barrier_ns = -1
        self.last_request_ns = -1
        self.last_sequence = -1
        self.deadline_ns = 0
        self.intent_epoch = None
        self.rates = (0.0, 0.0)
        self.output = self.rates
        self.ctrl_hex = "90 90 00"
        self.reason = ""
        self.recenter_result = None
        self.preset_mode = self.preset_result = None
        self.preset_step = self.preset_total = self.preset_shot_index = 0
        self.preset_settled = False
        self.preset_shots = preset_shots
        self.nonzero_cmds = self.sent = self.valid = 0
        self.skipped_ticks = 0
        self.last_tick = None
        self._periodic_due_ns = None
        self.intervals = deque(maxlen=600)
        self.lateness = deque(maxlen=600)
        self.tick_timing = dict.fromkeys(("scheduled_tick_ns", "worker_wakeup_ns", "decision_ns",
                                         "write_begin_ns", "write_end_ns", "feedback_received_ns"))

    def _unready_reason(self, now):
        if self.stopping.is_set():
            return "shutdown"
        if self.feedback is None or not self.feedback.safe:
            return "unsafe UART feedback"
        if self.port is not None and (self.feedback_ns is None or not (0 <= now - self.feedback_ns < FEEDBACK_NS)):
            return "UART feedback stale"
        if not self.live_ready():
            return "bridge frame stale"
        self.follow_bridge_stale_since_ns = None
        return None

    def _ready(self, now):
        return self._unready_reason(now) is None

    def _revoke(self, reason, now, result=None, *, preset_result="cancelled"):
        if self.state == "RECENTERING":
            self.recenter_result = result or "cancelled"
        if self.state == "PRESET":
            self.preset_result = preset_result
            self.preset_settled = False
        self.state = "OBSERVE"
        self.epoch += 1
        self.barrier_ns = max(now, self.barrier_ns)
        self.last_sequence = -1
        self.intent_epoch = None
        self.deadline_ns = 0
        self.rates = self.output = self._clear_shape()
        self.boundary_hold = False
        self.soft_limit_pending = False
        self.follow_bridge_stale_since_ns = None
        self.ctrl_hex = "90 90 00"
        self.nonzero_cmds = 0
        self.reason = reason

    def disarm(self, reason="disarmed"):
        with self.lock:
            self._revoke(reason, self.clock())
            self.wake.set()

    def cancel_follow(self, stamp=None):
        with self.lock:
            now = self.clock()
            self.follow_barrier_ns = max(self.follow_barrier_ns, now if stamp is None else stamp)
            if self.state == "FOLLOW":
                self._revoke("subject changed", now)
                self.wake.set()

    def arm(self, confirm, received_ns=None, epoch=None):
        if confirm is not True:
            raise ControlError(400, "confirm must be true")
        with self.lock:
            now = self.clock()
            if (received_ns is not None and received_ns <= self.barrier_ns
                    or epoch is not None and epoch != self.epoch):
                raise ControlError(409, "stale arm request")
            if self.state != "OBSERVE" or not self._ready(now):
                raise ControlError(409, "observe with valid feedback before arming")
            self._revoke("", now)
            self.state = "ARMED"
            self.ctrl_hex = "90 90 90"

    def jog(self, yaw, pitch, *, received_ns=None, epoch=None, sequence=None):
        with self.lock:
            if self.state != "ARMED":
                raise ControlError(403, "bench control is not armed")
            now = self.clock()
            if self.intent_epoch == self.epoch and self.deadline_ns and now >= self.deadline_ns:
                self._revoke("dead-man timeout", now)
                self.wake.set()
                raise ControlError(403, "dead-man timeout")
            stamp = now if received_ns is None else received_ns
            if (stamp <= max(self.barrier_ns, self.last_request_ns) or stamp > now
                    or now - stamp >= DEAD_MAN_NS or (epoch is not None and epoch != self.epoch)
                    or (sequence is not None and sequence <= self.last_sequence)):
                raise ControlError(409, "stale jog request")
            if any(type(rate) not in (int, float) or type(rate) is float and not math.isfinite(rate)
                   for rate in (yaw, pitch)):
                raise ControlError(400, "yaw_dps and pitch_dps must be finite numbers")
            if (yaw != 0 or pitch != 0) and (epoch is None or sequence is None):
                raise ControlError(409, "nonzero jog requires epoch and sequence")
            if not self._ready(now):
                self._revoke("feedback unavailable", now)
                self.wake.set()
                raise ControlError(403, "feedback unavailable")
            self.last_request_ns = stamp
            if sequence is not None:
                self.last_sequence = sequence
            rates = tuple(round(max(-MAX_RATE, min(MAX_RATE, rate)) * 10) / 10 for rate in (yaw, pitch))
            if self._outward(rates):
                self._revoke("encoder soft limit", now)
                self.wake.set()
                return self.rates
            self.rates = rates
            self.intent_epoch = self.epoch if any(rates) else None
            self.deadline_ns = stamp + DEAD_MAN_NS if any(rates) else 0
            if not any(rates):
                self.output = rates
                self.ctrl_hex = "90 90 90"
                self.wake.set()
            return rates

    def recenter(self, received_ns=None, epoch=None):
        with self.lock:
            now = self.clock()
            if self.state != "ARMED" or not self._ready(now):
                raise ControlError(403, "bench control with valid feedback is required")
            if (received_ns is not None and received_ns <= self.barrier_ns
                    or epoch is not None and epoch != self.epoch):
                raise ControlError(409, "stale recenter request")
            if abs(self.feedback.mtr_yaw) > YAW_LIMIT or abs(self.feedback.mtr_pitch) > PITCH_LIMIT:
                self._revoke("encoder soft limit", now)
                self.wake.set()
                raise ControlError(409, "encoder outside bench limits")
            self._revoke("", now)
            self.state = "RECENTERING"
            self.recenter_result = "running"
            self.deadline_ns = now + RECENTER_NS

    def follow(self, enable, *, epoch, sequence, received_ns=None):
        if type(enable) is not bool or any(type(value) is not int or value < 0 for value in (epoch, sequence)):
            raise ControlError(400, "follow requires a boolean enable and nonnegative epoch and sequence")
        with self.lock:
            now = self.clock()
            if not enable:
                self._revoke("follow disabled", now)
                self.wake.set()
                return
            if self.state not in ("ARMED", "FOLLOW"):
                raise ControlError(403, "bench control is not armed")
            if self.intent_epoch == self.epoch and now >= self.deadline_ns:
                self._revoke("dead-man timeout", now)
                self.wake.set()
                raise ControlError(403, "dead-man timeout")
            stamp = now if received_ns is None else received_ns
            if (epoch != self.epoch or sequence <= self.last_sequence or stamp > now
                    or stamp <= max(self.last_request_ns, self.barrier_ns, self.follow_barrier_ns)
                    or now - stamp >= FOLLOW_DEAD_MAN_NS):
                raise ControlError(409, "stale follow request")
            _, reason = self._follow_rates(now)
            if reason:
                self._revoke(reason, now)
                self.wake.set()
                raise ControlError(403, reason)
            if self.boundary_hold:
                self.soft_limit_pending = True
                self.rates = self.output = self._clear_shape()
                self.wake.set()
            entering = self.state == "ARMED"
            if entering:
                self.rates = self.output = self._clear_shape()
                self.ctrl_hex = "90 90 90"
            self.state = "FOLLOW"
            self.last_request_ns, self.last_sequence = stamp, sequence
            self.intent_epoch = self.epoch
            self.deadline_ns = stamp + FOLLOW_DEAD_MAN_NS

    def preset(self, enable, *, action=None, shots=3, start_yaw=_DEFAULT_YAW, end_yaw=_DEFAULT_YAW,
               pitch=0.0, duration_s=15.0, interval_s=2.0, epoch, sequence, received_ns=None):
        if type(enable) is not bool:
            raise ControlError(400, "enable must be a boolean")
        with self.lock:
            now = self.clock()
            if not enable:
                self._revoke("preset stopped", now)
                self.wake.set()
                return
            if self.state not in ("ARMED", "PRESET"):
                raise ControlError(403, "bench control is not armed")
            if any(type(value) is not int or value < 0 for value in (epoch, sequence)):
                raise ControlError(400, "epoch and sequence must be nonnegative integers")
            entering = self.state == "ARMED"
            if self.intent_epoch == self.epoch and now >= self.deadline_ns:
                self._revoke("dead-man timeout", now)
                self.wake.set()
                raise ControlError(403, "dead-man timeout")
            if not entering and now >= self.preset_run_deadline_ns:
                self._revoke("preset timed out", now, preset_result="timeout")
                self.wake.set()
                raise ControlError(403, "preset timed out")
            stamp = now if received_ns is None else received_ns
            if (epoch != self.epoch or sequence <= self.last_sequence or stamp > now
                    or stamp <= max(self.barrier_ns, self.last_request_ns) or now - stamp >= FOLLOW_DEAD_MAN_NS):
                raise ControlError(409, "stale preset request")
            action = self.preset_mode if action is None and not entering else action
            if action not in ("panorama", "motionlapse"):
                raise ControlError(400, "invalid preset action")
            if not entering and action != self.preset_mode:
                raise ControlError(409, "preset already running")
            if action == "panorama" and (type(shots) is not int or shots not in (3, 5)):
                raise ControlError(400, "panorama requires 3 or 5 shots")
            default_yaw = (30.0 if shots == 3 else 45.0) if action == "panorama" else 35.0
            start_yaw = -default_yaw if start_yaw is _DEFAULT_YAW else start_yaw
            end_yaw = default_yaw if end_yaw is _DEFAULT_YAW else end_yaw
            for angle, limit in ((start_yaw, PRESET_YAW_LIMIT), (end_yaw, PRESET_YAW_LIMIT),
                                 (pitch, PRESET_PITCH_LIMIT)):
                if type(angle) not in (int, float) or not -limit <= angle <= limit:
                    raise ControlError(400, "preset waypoint outside angle bounds")
            if action == "motionlapse" and (
                    type(duration_s) not in (int, float) or not 5.0 <= duration_s <= PRESET_LAPSE_MAX_DURATION_S
                    or type(interval_s) not in (int, float) or not 0.5 <= interval_s <= duration_s
                    or start_yaw == end_yaw or abs(end_yaw - start_yaw) > PRESET_MAX_RATE * duration_s):
                raise ControlError(400, "motionlapse duration, interval or slew rate outside bounds")
            reason = self._unready_reason(now)
            if not reason and (self._follow_hard_limit() or entering and any(
                    abs(angle) > limit for angle, limit in self._follow_limit_axes())):
                reason = "encoder soft limit"
            if reason:
                self._revoke(reason, now)
                self.wake.set()
                raise ControlError(403, reason)
            if entering:
                self.state = "PRESET"
                self.rates = self.output = (0.0, 0.0)
                self.ctrl_hex = "90 90 90"
                self.preset_mode, self.preset_result = action, "running"
                self.preset_step = self.preset_shot_index = 0
                self.preset_settled = False
                self.preset_pitch = pitch
                self.preset_run_deadline_ns = now + PRESET_PANO_TIMEOUT_NS
                if action == "panorama":
                    self.preset_total = shots
                    self.preset_waypoints = tuple(start_yaw + (end_yaw - start_yaw) * i / (shots - 1)
                                                  for i in range(shots))
                else:
                    self.preset_start_yaw, self.preset_end_yaw = start_yaw, end_yaw
                    self.preset_yaw_rate = (end_yaw - start_yaw) / duration_s
                    self.preset_duration_ns = round(duration_s * 1e9)
                    self.preset_interval_ns = round(interval_s * 1e9)
                    self.preset_total = 1 + (self.preset_duration_ns + self.preset_interval_ns - 1) // self.preset_interval_ns
                    self.preset_sweep_ns = None
            self.last_request_ns, self.last_sequence = stamp, sequence
            self.intent_epoch = self.epoch
            self.deadline_ns = stamp + FOLLOW_DEAD_MAN_NS

    def set_follow_profile(self, name):
        if not isinstance(name, str) or name not in FOLLOW_PROFILES:
            raise ControlError(400, "invalid follow profile")
        with self.lock:
            self.follow_profile = name

    def _follow_limit_axes(self):
        # Pitch intent has the opposite polarity from its joint encoder.
        return ((self.feedback.mtr_yaw, YAW_LIMIT), (-self.feedback.mtr_pitch, PITCH_LIMIT))

    def _at_soft_limit(self, rates):
        return any(abs(angle) >= limit and rate * angle > 0
                   for rate, (angle, limit) in zip(rates, self._follow_limit_axes()))

    @staticmethod
    def _taper(rate, angle, limit):
        if rate * angle > 0:
            rate *= max(0.0, min(1.0, (limit - abs(angle)) / SOFT_LIMIT_TAPER_DEG))
        return round(rate * 10) / 10

    def _hold_stale_follow(self, reason, now):
        if self.state != "FOLLOW" or reason != "bridge frame stale" or self._follow_hard_limit():
            return False
        if self.follow_bridge_stale_since_ns is None:
            self.follow_bridge_stale_since_ns = now
        return 0 <= now - self.follow_bridge_stale_since_ns < FOLLOW_BRIDGE_HOLD_NS

    def _follow_rates(self, now):
        self.follow_guard = None
        zero = (0.0, 0.0)
        reason = self._unready_reason(now)
        if reason:
            if self._hold_stale_follow(reason, now):
                self.boundary_hold = False
                return zero, None
            return zero, reason
        if self._follow_hard_limit():
            return zero, "encoder soft limit"
        plan = self.follow_plan(now, self.feedback)
        if isinstance(plan, tuple) and len(plan) == 3 and callable(plan[2]):
            plan, self.follow_guard = plan[:2], plan[2]
        if not isinstance(plan, (tuple, list)) or len(plan) != 2 or any(
                type(rate) is not int and (type(rate) is not float or not math.isfinite(rate)) for rate in plan):
            reason = self._unready_reason(now)
            if reason:
                return (zero, None) if self._hold_stale_follow(reason, now) else (zero, reason)
            return zero, "follow observation unavailable"
        max_rate, _ = FOLLOW_PROFILES[self.follow_profile]
        self.boundary_hold = self._at_soft_limit(plan) or self._at_soft_limit(self.output)
        if self.boundary_hold:
            return zero, None
        rates = tuple(self._taper(max(-max_rate, min(max_rate, rate)), angle, limit)
                      for rate, (angle, limit) in zip(plan, self._follow_limit_axes()))
        return rates, None

    def _follow_hard_limit(self):
        return any(abs(angle) >= limit + HARD_LIMIT_MARGIN_DEG for angle, limit in self._follow_limit_axes())

    def _outward(self, rates):
        if self.state == "FOLLOW":
            return any(rate * angle > 0 and abs(angle) >= limit + HARD_LIMIT_MARGIN_DEG
                       for rate, (angle, limit) in zip(rates, self._follow_limit_axes()))
        return any(rate * angle > 0 and abs(angle) + abs(rate) * (FEEDBACK_NS / 1e9) >= limit
                   for rate, (angle, limit) in zip(rates, self._follow_limit_axes()))

    def _preset_shot(self, now):
        self.preset_shot_index += 1
        self.preset_step += 1
        if self.preset_shots is not None:
            self.preset_shots.append((self, self.epoch, self.preset_mode, self.preset_shot_index,
                                      self.feedback.mtr_yaw, self.feedback.mtr_pitch, now))

    def _preset_command(self, now, elapsed):
        zero = (0.0, 0.0)
        if now >= self.deadline_ns:
            self._revoke("dead-man timeout", now)
            return zero
        if now >= self.preset_run_deadline_ns:
            self._revoke("preset timed out", now, preset_result="timeout")
            return zero
        if self._follow_hard_limit() or self._outward(self.output):
            self._revoke("encoder soft limit", now)
            return zero
        yaw = self.feedback.mtr_yaw
        pitch_error = self.feedback.mtr_pitch - self.preset_pitch
        if self.preset_mode == "panorama":
            yaw_error = self.preset_waypoints[self.preset_step] - yaw
            if abs(yaw_error) <= PRESET_TOL_DEG and abs(pitch_error) <= PRESET_TOL_DEG:
                if not self.preset_settled:
                    self.preset_settled = True
                    self.preset_settle_start_ns = now
                elif now - self.preset_settle_start_ns >= PRESET_SETTLE_NS:
                    self._preset_shot(now)
                    self.preset_settled = False
                    if self.preset_step == self.preset_total:
                        self._revoke("", now, preset_result="completed")
                return zero
            self.preset_settled = False
            yaw_rate = 2.0 * yaw_error
        else:
            if self.preset_sweep_ns is None:
                # Reach the start waypoint before starting the timed constant-rate sweep.
                yaw_error = self.preset_start_yaw - yaw
                tolerance = min(PRESET_TOL_DEG, abs(self.preset_end_yaw - self.preset_start_yaw) / 4)
                if abs(yaw_error) <= tolerance and abs(pitch_error) <= PRESET_TOL_DEG:
                    self.preset_sweep_ns = now
                    self.preset_sweep_start_yaw = yaw
                    self.preset_run_deadline_ns = now + self.preset_duration_ns + FEEDBACK_NS
                    self._preset_shot(now)
                    return zero
                yaw_rate = 2.0 * yaw_error
            else:
                elapsed_run = now - self.preset_sweep_ns
                direction = math.copysign(1, self.preset_yaw_rate)
                progress = direction * (yaw - self.preset_sweep_start_yaw)
                remaining = direction * (self.preset_end_yaw - yaw)
                minimum_progress = min(PRESET_TOL_DEG, abs(self.preset_end_yaw - self.preset_sweep_start_yaw) / 2)
                if elapsed_run >= self.preset_duration_ns or (remaining <= PRESET_TOL_DEG and progress >= minimum_progress):
                    self._preset_shot(now)
                    self.preset_total = self.preset_shot_index
                    self._revoke("", now, preset_result="completed")
                    return zero
                if elapsed_run >= self.preset_shot_index * self.preset_interval_ns:
                    self._preset_shot(now)
                yaw_rate = self.preset_yaw_rate
        target = (yaw_rate, 2.0 * pitch_error)
        if self._at_soft_limit(target):
            self._revoke("encoder soft limit", now)
            return zero
        dt = max(0, min(elapsed, PERIOD_NS)) / 1e9
        rates = self._slewed_rates(target, PRESET_MAX_RATE,
                                   math.floor(PRESET_ACCEL * dt * 10))
        if self._outward(rates):
            self._revoke("encoder soft limit", now)
            return zero
        return rates

    def _command(self, now, elapsed=PERIOD_NS):
        if self.state not in ("OBSERVE", "FOLLOW"):
            reason = self._unready_reason(now)
            if reason:
                self._revoke(reason, now)
        if self.state == "PRESET":
            return self._preset_command(now, elapsed)
        if self.state == "RECENTERING":
            if now >= self.deadline_ns:
                self._revoke("recenter timed out", now, "timeout")
            elif abs(self.feedback.mtr_yaw) <= 1.5:
                self._revoke("", now, "centered")
            elif abs(self.feedback.mtr_yaw) > YAW_LIMIT or abs(self.feedback.mtr_pitch) > PITCH_LIMIT:
                self._revoke("encoder soft limit", now)
        if self.state in ("ARMED", "FOLLOW") and self.intent_epoch == self.epoch:
            if now >= self.deadline_ns:
                self._revoke("dead-man timeout", now)
            elif self.state == "FOLLOW":
                rates, reason = self._follow_rates(now)
                if reason:
                    self._revoke(reason, now)
                    return self.output
                if self.soft_limit_pending:
                    self.soft_limit_pending = False
                    self.boundary_hold = True
                    return self._clear_shape()
                if not any(rates):
                    return self._clear_shape()
                if self.follow_slew or self.enable_jerk_limit:
                    max_rate, max_accel = FOLLOW_PROFILES[self.follow_profile]
                    dt = max(0, min(elapsed, 2 * PERIOD_NS)) / 1e9
                    if self.enable_jerk_limit:
                        rates = self._jerked_rates(rates, max_rate, max_accel, dt)
                    else:
                        # Floor the step to the wire resolution to stay inside the budget.
                        rates = self._slewed_rates(rates, max_rate, math.floor(max_accel * dt * 10))
                    if self._outward(rates) or self._at_soft_limit(rates):
                        self._revoke("encoder soft limit", now)
                        return self.output
                return rates
            elif self._outward(self.rates):
                self._revoke("encoder soft limit", now)
            else:
                return self.rates
        return self._clear_shape()

    def _clear_shape(self):
        self._shaped_velocity = self._shaped_accel = (0.0, 0.0)
        return self._shaped_velocity

    def _jerked_rates(self, rates, max_rate, max_accel, dt):
        if dt <= 0:
            return self._clear_shape()
        velocities, accelerations = [], []
        step = FOLLOW_JERK_DEG_S3 * dt
        half_dt = dt / 2
        for target, velocity, accel, (angle, limit) in zip(
                rates, self._shaped_velocity, self._shaped_accel, self._follow_limit_axes()):
            error = target - velocity
            distance = abs(error)
            brake = 2 * distance / (math.sqrt(2 * distance / FOLLOW_JERK_DEG_S3 + half_dt**2) + half_dt)
            desired = math.copysign(min(max_accel, brake, distance / dt), error)
            accel += max(-step, min(step, desired - accel))
            velocity += accel * dt
            if not self._taper(-max_rate, angle, limit) <= velocity <= self._taper(max_rate, angle, limit):
                self.boundary_hold = self._at_soft_limit(self._shaped_velocity)
                return self._clear_shape()
            velocities.append(velocity)
            accelerations.append(accel)
        self._shaped_velocity = tuple(velocities)
        self._shaped_accel = tuple(accelerations)
        return tuple(round(rate * 10) / 10 for rate in velocities)

    def _slewed_rates(self, rates, max_rate, max_step):
        result = []
        for previous, target, (angle, limit) in zip(self.output, rates, self._follow_limit_axes()):
            previous, target = round(previous * 10), round(target * 10)
            rate = (previous + max(-max_step, min(max_step, target - previous))) / 10
            # A shrinking limit envelope or profile cap takes priority over the ramp.
            lower = self._taper(-max_rate, angle, limit)
            upper = self._taper(max_rate, angle, limit)
            result.append(max(lower, min(upper, rate)))
        return tuple(result)

    def _write_state_valid(self, write_now, state):
        if self.stopping.is_set():
            self._revoke("shutdown", write_now)
            return False
        if self.state != state:
            return False
        if any(self.output) and self.intent_epoch != self.epoch:
            self._revoke("stale motion intent", write_now)
            return False
        if (self.feedback is None or not self.feedback.safe or self.feedback_ns is None
                or not (0 <= write_now - self.feedback_ns < FEEDBACK_NS)):
            self._revoke("UART feedback stale", write_now)
            return False
        if self.deadline_ns and write_now >= self.deadline_ns:
            self._revoke("dead-man timeout", write_now)
            return False
        if self.state == "PRESET" and self.preset_run_deadline_ns and write_now >= self.preset_run_deadline_ns:
            self._revoke("preset timed out", write_now, preset_result="timeout")
            return False
        if self.last_tick is not None and not (0 <= write_now - self.last_tick < FEEDBACK_NS):
            self._revoke("missed UART tick", write_now)
            return False
        if (self._periodic_due_ns is not None and any(self.output)
                and write_now - self._periodic_due_ns >= PERIOD_NS):
            self._revoke("missed UART tick", write_now)
            return False
        return True

    def _pre_write_valid(self, follow_valid=None):
        state = self.state
        if self.port is None or state not in ("ARMED", "FOLLOW", "PRESET"):
            return True
        write_now = self.clock()
        if not self._write_state_valid(write_now, state):
            return False
        reason = self._unready_reason(write_now)
        if reason:
            if not self._hold_stale_follow(reason, write_now):
                self._revoke(reason, write_now)
        observation_valid = reason is None and (follow_valid is None or follow_valid(self.clock()))
        final_now = self.clock()
        if final_now < write_now:
            self._revoke("UART clock moved backwards", final_now)
            return False
        return self._write_state_valid(final_now, state) and observation_valid

    def tick(self, now=None, *, scheduled_ns=None, periodic=False, force_hold=False):
        wakeup = self.clock() if now is None else now
        with self.lock:
            now = self.clock() if now is None else now
            scheduled = wakeup if scheduled_ns is None else scheduled_ns
            self._periodic_due_ns = scheduled if periodic else None
            self.lateness.append(max(0, wakeup - scheduled) / 1e6)
            self.tick_timing.update(scheduled_tick_ns=scheduled, worker_wakeup_ns=wakeup, decision_ns=None,
                                    write_begin_ns=None, write_end_ns=None, feedback_received_ns=None)
            if isinstance(self.port, SerialPort) and hasattr(self.port, "_rx"):
                self._poll_feedback(locked=True)
            skipped = max(0, now - scheduled) // PERIOD_NS if periodic else 0
            self.skipped_ticks += skipped
            elapsed = PERIOD_NS if self.last_tick is None else now - self.last_tick
            jitter_hold = skipped > 0 or force_hold
            if elapsed < 0:
                self._revoke("UART clock moved backwards", now)
            elif self.last_tick is not None:
                self.intervals.append(elapsed / 1e6)
                if self.state != "OBSERVE" and (skipped >= 2 or
                        self.state == "PRESET" and elapsed >= FEEDBACK_NS):
                    self._revoke("missed UART tick", now)
                elif self.port is not None and elapsed >= 2 * PERIOD_NS and self.state != "OBSERVE":
                    if self.state in ("FOLLOW", "PRESET") and elapsed < FEEDBACK_NS:
                        jitter_hold = True
                    else:
                        self._revoke("missed UART tick", now)
            self.last_tick = now
            self.output = self._command(now, elapsed)
            if jitter_hold:
                self.output = self._clear_shape()
            self.tick_timing["decision_ns"] = self.clock()
            guard = (self.follow_guard() if self.state == "FOLLOW" and any(self.output) and self.follow_guard
                     else nullcontext())
            with guard as follow_valid:
                valid = self._pre_write_valid(follow_valid) if follow_valid else self._pre_write_valid()
                if not valid:
                    self.output = self._clear_shape()
                def commit_valid():
                    valid = self._pre_write_valid(follow_valid)
                    self.tick_timing["write_begin_ns"] = self.clock()
                    if not valid:
                        self.output = self._clear_shape()
                        lock = self.state in ("ARMED", "FOLLOW", "PRESET")
                        replacement = request_frame(lock_yaw=lock)
                        self.ctrl_hex = " ".join(f"{replacement[index]:02x}" for index in (4, 7, 10))
                        return replacement
                    return True

                lock_yaw = self.state in ("ARMED", "FOLLOW", "PRESET")
                packet = request_frame(*self.output, lock_yaw=lock_yaw)
                self.ctrl_hex = " ".join(f"{packet[index]:02x}" for index in (4, 7, 10))
                self.sent += 1
                try:
                    if self.port is not None:
                        try:
                            if isinstance(self.port, SerialPort):
                                written = self.port.write(packet, validate=commit_valid)
                            else:
                                self.tick_timing["write_begin_ns"] = self.clock()
                                written = self.port.write(packet)
                        finally:
                            if self.tick_timing["write_begin_ns"] is not None:
                                self.tick_timing["write_end_ns"] = self.clock()
                        if isinstance(written, (bytes, bytearray)) and written != packet:
                            packet = bytes(written)
                            self.output = self._clear_shape()
                            self.ctrl_hex = " ".join(f"{packet[index]:02x}" for index in (4, 7, 10))
                except OSError as exc:
                    self._revoke(str(exc), now)
                    self.feedback_ns = None
                    if packet != request_frame():
                        try:
                            self.port.write(request_frame())
                        except OSError:
                            pass
                    return
            self.nonzero_cmds += bool(any(self.output))
            if self.port is None:
                yaw, pitch = self.output
                dt = max(0, min(elapsed, 2 * PERIOD_NS)) / 1e9
                mtr_yaw = self.feedback.mtr_yaw + yaw * dt
                if self.state == "RECENTERING":
                    mtr_yaw *= math.exp(-dt)
                mtr_pitch = self.feedback.mtr_pitch - pitch * dt
                self.feedback = Feedback(cam_pitch=-mtr_pitch, cam_yaw=mtr_yaw,
                                         mtr_yaw=mtr_yaw, mtr_pitch=mtr_pitch)
                self.valid += 1
                return
        self._poll_feedback()

    def _poll_feedback(self, *, locked=False):
        try:
            feedback = self.port.read()
        except (OSError, ValueError) as exc:
            with nullcontext() if locked else self.lock:
                was_active = self.state in ("ARMED", "FOLLOW", "PRESET")
                self.feedback_ns = None
                self._revoke(str(exc), self.clock())
                if was_active and not locked:
                    self.wake.set()
        else:
            if feedback is None:
                return
            received_ns = self.clock()
            submitted_ns = getattr(self.port, "last_report_ns", None) if isinstance(self.port, SerialPort) else None
            with nullcontext() if locked else self.lock:
                self.valid += 1
                self.feedback, self.feedback_ns = feedback, received_ns if submitted_ns is None else submitted_ns
                self.tick_timing["feedback_received_ns"] = received_ns
                if self.state in ("FOLLOW", "PRESET"):
                    limit_hit = self._follow_hard_limit() or (self.state == "PRESET" and self._outward(self.output))
                else:
                    limit_hit = self.state in ("ARMED", "RECENTERING") and (
                        abs(feedback.mtr_yaw) > YAW_LIMIT or abs(feedback.mtr_pitch) > PITCH_LIMIT
                        or self.state == "ARMED" and self._outward(self.output))
                if not feedback.safe or limit_hit:
                    was_active = self.state in ("ARMED", "FOLLOW", "PRESET")
                    reason = "encoder soft limit" if feedback.safe else "unsafe UART feedback"
                    self._revoke(reason, received_ns)
                    if not feedback.safe:
                        self.feedback_ns = None
                    if was_active and not locked:
                        self.wake.set()
                elif self.state == "FOLLOW" and self._at_soft_limit(self.output):
                    self.output = self._clear_shape()
                    self.boundary_hold = True
                    self.soft_limit_pending = True
                    if not locked:
                        self.wake.set()

    def media_motion_context(self):
        with self.lock:
            context = dict(epoch=self.epoch, hold=int(self.boundary_hold or self.soft_limit_pending), stamp_ns=0)
            if (self.port is not None and self.state == "FOLLOW" and self.feedback is not None
                    and self.feedback.safe and self.feedback_ns is not None
                    and 0 <= self.clock() - self.feedback_ns <= FEEDBACK_NS):
                context.update(stamp_ns=self.feedback_ns, yaw_dps=self.feedback.gyro_yaw_dps,
                               pitch_dps=self.feedback.gyro_pitch_dps)
            return context

    def snapshot(self):
        with self.lock:
            feedback = asdict(self.feedback) if self.feedback is not None else {}
            intervals = tuple(self.intervals)
            lateness = tuple(self.lateness)
            feedback.update(self.tick_timing)
            feedback.update(state=self.state, armed=self.state == "ARMED", epoch=self.epoch,
                            ctrl_hex=self.ctrl_hex, yaw_dps=self.output[0], pitch_dps=self.output[1],
                            roll_dps=0, nonzero_cmds=self.nonzero_cmds, reason=self.reason,
                            recenter_result=self.recenter_result, ready=self._ready(self.clock()),
                            valid_ratio=self.valid / self.sent if self.sent else None,
                            yaw_limit=YAW_LIMIT, pitch_limit=PITCH_LIMIT, follow_profile=self.follow_profile,
                            boundary_hold=self.boundary_hold,
                            skipped_ticks=self.skipped_ticks,
                            preset=dict(mode=self.preset_mode, step=self.preset_step, total=self.preset_total,
                                        shot_index=self.preset_shot_index, settled=self.preset_settled,
                                        result=self.preset_result))
        ordered = sorted(intervals)
        feedback["p95_ms"] = ordered[math.ceil(0.95 * len(ordered)) - 1] if ordered else None
        ordered = sorted(lateness)
        for percentile in (50, 95, 99):
            feedback[f"lateness_p{percentile}_ms"] = (
                ordered[math.ceil(percentile * len(ordered) / 100) - 1] if ordered else None)
        feedback["lateness_max_ms"] = ordered[-1] if ordered else None
        return feedback

    def start(self):
        worker = threading.Thread(target=self._run, name="studio-gimbal")
        worker.start()
        self.worker = worker

    def _run(self):
        due = self.clock()
        try:
            while not self.stopping.is_set():
                with self.lock:
                    target = due
                    if self.intent_epoch == self.epoch and self.deadline_ns:
                        target = min(target, self.deadline_ns)
                    elif self.state == "RECENTERING" and self.deadline_ns:
                        target = min(target, self.deadline_ns)
                    if self.state == "PRESET":
                        target = min(target, self.preset_run_deadline_ns)
                if self.wake.wait(max(0, target - self.clock()) / 1e9):
                    self.wake.clear()
                if self.stopping.is_set():
                    break
                if self.clock() >= due:
                    self.tick(scheduled_ns=due, periodic=True)
                    due += ((max(due, self.last_tick) - due) // PERIOD_NS + 1) * PERIOD_NS
                else:
                    self.tick(scheduled_ns=target, force_hold=True)
        finally:
            if not self.stopping.is_set():
                with self.lock:
                    self.feedback = self.feedback_ns = None
                    self._revoke("control worker exited", self.clock())
            if self.port is not None:
                try:
                    self.port.write(request_frame())
                except OSError:
                    pass

    def quiesce(self, reason="shutdown"):
        with self.lock:
            if not self.stopping.is_set():
                self.stopping.set()
                self._revoke(reason, self.clock())
                self.wake.set()
        if self.worker is not None:
            self.worker.join()

    def close(self):
        self.quiesce()
        if self.port is not None:
            self.port.close()
