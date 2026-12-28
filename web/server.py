"""Run with `python -B web/server.py` for the offline Pocket Studio."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from urllib.parse import urlsplit

if __package__:
    from .gimbal_controller import ControlError, GimbalController, SerialPort
    from .milestones_data import MILESTONES
else:
    from gimbal_controller import ControlError, GimbalController, SerialPort
    from milestones_data import MILESTONES


WEB = Path(__file__).resolve().parent
STATIC = {"/": ("index.html", "text/html"), "/styles.css": ("styles.css", "text/css"),
          "/app.js": ("app.js", "text/javascript")}


def finite_unit(value):
    return type(value) in (float, int) and 0 <= value <= 1


def hit(track, x, y):
    return track["x1"] <= x < track["x2"] and track["y1"] <= y < track["y2"]


class Bridge:
    def __init__(self, command, runtime):
        self.runtime = runtime
        self.condition = threading.Condition()
        self.latest = {}
        self.observed = 0.0
        self.serial = 0
        self.pending = {}
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        try:
            os.set_blocking(self.process.stdin.fileno(), False)
            self.reader = threading.Thread(target=self._read, name="studio-bridge")
            self.reader.start()
        except BaseException:
            self.process.kill()
            self.process.communicate()
            raise

    def _read(self):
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
        finally:
            with self.condition:
                self.observed = 0.0
                self.condition.notify_all()

    def connected(self):
        return time.monotonic() - self.observed < 0.5 and self.process.poll() is None

    def ready(self):
        return self.connected() and self.latest.get("camera", {}).get("fresh", False)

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
                ok = self.condition.wait_for(lambda: self.pending[ident] is not None
                                             or self.process.poll() is not None, timeout)
                result = self.pending[ident] if ok else None
            finally:
                self.pending.pop(ident)
        if result is None:
            raise ControlError(503, "media bridge did not acknowledge the command")
        if not result.get("ok"):
            raise ControlError(409, result.get("error", "media command rejected"))
        return result

    def jpeg(self):
        if not self.ready():
            return None
        try:
            path = self.runtime / "live.jpg"
            with path.open("rb") as image:
                if time.time() - os.fstat(image.fileno()).st_mtime > 0.75:
                    return None
                data = image.read(1024 * 1024 + 1)
        except OSError:
            return None
        if 4 < len(data) <= 1024 * 1024 and data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9"):
            return data
        return None

    def close(self):
        try:
            self.send("quit", reply=False)
        except ControlError:
            pass
        self.process.stdin.close()
        try:
            self.process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.reader.join()


class Studio:
    def __init__(self, bridge=None, port=None, record_dir=None, *, start_worker=True):
        self.bridge, self.record_dir = bridge, record_dir
        self.mode = "x5" if bridge else "mock"
        self.start = time.monotonic()
        self.subject_lock = threading.Lock()
        self.subject_id = None
        self.subject_generation = 0
        self.subject_barrier = -1
        self.record_lock = threading.Lock()
        self.mock_record_started = None
        self.gimbal = GimbalController(port, live_ready=bridge.ready if bridge else lambda: True)
        if start_worker:
            self.gimbal.start()

    def _mock_tracks(self):
        age = time.monotonic() - self.start
        tracks = []
        for ident, center, offset, top in ((7, 0.42, 0.0, 0.2), (12, 0.72, 1.5, 0.27)):
            x = center + 0.055 * math.sin(age * 0.6 + offset)
            tracks.append(dict(track_id=ident, score=0.97 if ident == 7 else 0.89,
                               x1=x - 0.095, y1=top, x2=x + 0.095, y2=0.87))
        return tracks

    def _system(self):
        path = self.record_dir or WEB
        try:
            free = shutil.disk_usage(path).free // (1024 * 1024)
        except OSError:
            free = None
        stats = dict(fd=None, rss_kib=None, temp_c=None, disk_mib=free)
        if self.bridge:
            proc = Path("/proc") / str(self.bridge.process.pid)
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
        if self.bridge:
            latest = self.bridge.latest if self.bridge.connected() else {}
            camera = latest.get("camera", {})
            tracks = latest.get("tracks", []) if camera.get("fresh") else []
            bpu = latest.get("bpu", {})
            record = latest.get("record", {"active": False})
            with self.subject_lock:
                subject = self.subject_id if tracks and latest.get("subject_id") == self.subject_id else None
            framing = latest.get("framing", {})
            if subject is None:
                framing = {"reference_y": framing.get("reference_y", 0.35)}
            sharpness = latest.get("sharpness", {}) if camera.get("fresh") else {}
        else:
            age = time.monotonic() - self.start
            camera = dict(width=640, height=360, capture_fps=30, frame_id=int(age * 30), fresh=True)
            bpu = dict(bpu_ms=14 + 0.7 * math.sin(age), enabled=True)
            tracks = self._mock_tracks()
            with self.subject_lock:
                subject = self.subject_id
            selected = next((track for track in tracks if track["track_id"] == subject), None)
            framing = dict(reference_y=0.35, anchor=None, source="mock")
            if selected:
                framing["anchor"] = [(selected["x1"] + selected["x2"]) / 2, selected["y1"] + 0.10]
            sharpness = dict(laplacian_var=112 + 4 * math.sin(age), label="sharp")
            started = self.mock_record_started
            record = dict(active=started is not None, simulated=True)
            if started is not None:
                record["elapsed_s"] = time.monotonic() - started
        return dict(mode=self.mode, camera=camera, bpu=bpu, tracks=tracks, subject_id=subject,
                    framing=framing, sharpness=sharpness, system=self._system(),
                    gimbal=self.gimbal.snapshot(), record=record)

    def status(self):
        gimbal = self.gimbal.snapshot()
        recording = (self.bridge.connected() and self.bridge.latest.get("record", {}).get("active", False)
                     if self.bridge else self.mock_record_started is not None)
        return dict(mode=self.mode, uptime_s=time.monotonic() - self.start, recording=recording,
                    armed=gimbal["armed"], gimbal_state=gimbal["state"], epoch=gimbal["epoch"],
                    bridge_connected=bool(self.bridge and self.bridge.connected()))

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
            if stamp <= self.subject_barrier:
                raise ControlError(409, "stale subject selection")
            self.subject_barrier = stamp
            self.subject_generation += 1
            generation = self.subject_generation
            if self.bridge:
                if not self.bridge.ready():
                    raise ControlError(503, "camera is unavailable")
                self.subject_id = None
                command_id = self.bridge.send("select", fields)
            else:
                matches = [track["track_id"] for track in self._mock_tracks()
                           if (track["track_id"] == track_id if track_id is not None else hit(track, x, y))]
                if len(matches) != 1:
                    raise ControlError(409, "no unique visible subject")
                self.subject_id = matches[0]
                return {"subject_id": self.subject_id}
        result = self.bridge.wait(command_id)
        with self.subject_lock:
            if generation != self.subject_generation:
                raise ControlError(409, "subject selection was revoked")
            self.subject_id = result["subject_id"]
            return {"subject_id": self.subject_id}

    def cancel(self):
        with self.subject_lock:
            self.subject_barrier = time.perf_counter_ns()
            self.subject_generation += 1
            self.subject_id = None
            if self.bridge:
                try:
                    self.bridge.send("cancel", reply=False)
                except ControlError as exc:
                    return False, str(exc)
            return True, None

    def record(self, active):
        with self.record_lock:
            if self.bridge:
                ident = self.bridge.send("record_start" if active else "record_stop")
                result = self.bridge.wait(ident, timeout=5)
                return {key: value for key, value in result.items() if key not in ("type", "id", "ok")}
            if active and self.mock_record_started is None:
                self.mock_record_started = time.monotonic()
            if not active:
                self.mock_record_started = None
            return dict(recording=active, simulated=True)

    def _mock_image(self):
        return [(int(t["x1"] * 640), int(t["y1"] * 360), int(t["x2"] * 640), int(t["y2"] * 360))
                for t in self._mock_tracks()]

    def jpeg(self):
        if self.bridge:
            return self.bridge.jpeg()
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
        jpeg = self.jpeg()
        if jpeg:
            return "image/jpeg", jpeg
        if self.bridge:
            raise ControlError(503, "waiting for a live JPEG frame")
        shapes = "".join(f'<rect x="{x1}" y="{y1}" width="{x2-x1}" height="{y2-y1}" rx="23" fill="#69684f"/>'
                         for x1, y1, x2, y2 in self._mock_image())
        return "image/svg+xml", ('<svg xmlns="http://www.w3.org/2000/svg" width="640" height="360" '
                                 'viewBox="0 0 640 360"><title>Offline mock snapshot</title>'
                                 '<path fill="#1b2028" d="M0 0h640v360H0z"/>'
                                 '<path fill="#292e35" d="M0 285h640v75H0z"/>' + shapes + '</svg>').encode()

    def post(self, path, body, stamp):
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
        elif path == "/api/subject/select":
            return self.select_subject(body, stamp)
        elif path in ("/api/record/start", "/api/record/stop"):
            return self.record(path.endswith("/start"))
        else:
            raise ControlError(404, "unknown endpoint")
        return self.status()

    def close(self):
        self.gimbal.close()
        if self.bridge:
            self.bridge.close()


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
            frame = studio.jpeg()
            if not frame:
                raise ControlError(503, "MJPEG unavailable; use the Canvas preview")
            self.send_response(200)
            self._headers("multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            while frame is not None and not studio.gimbal.stopping.is_set():
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                 + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")
                if studio.gimbal.stopping.wait(0.10):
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
            if path == "/api/gimbal/jog" and not self.server.studio.gimbal.snapshot()["armed"]:
                raise ControlError(403, "bench control is not armed")
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 <= length <= 4096:
                raise ControlError(400, "invalid JSON body length")
            if length and self.headers.get_content_type() != "application/json":
                raise ControlError(415, "expected application/json")
            body = json.loads(self.rfile.read(length)) if length else {}
            if not isinstance(body, dict):
                raise ControlError(400, "expected a JSON object")
            self._json(200, self.server.studio.post(path, body, stamp))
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
    parser.add_argument("--no-bpu", action="store_true")
    args = parser.parse_args(argv)
    if args.mode == "x5" and (not sys.platform.startswith("linux") or not args.bridge or not args.record_dir):
        parser.error("X5 mode requires Linux, --bridge and --record-dir")

    def stop(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    try:
        with StudioServer(args.port) as server, tempfile.TemporaryDirectory(prefix="pocket-studio-") as directory:
            if args.mode == "x5":
                record_dir = args.record_dir.resolve()
                record_dir.mkdir(parents=True, exist_ok=True)
                runtime = Path(directory)
                command = [str(args.bridge.resolve()), "--runtime-dir", directory, "--record-dir", str(record_dir)]
                if args.no_bpu:
                    command.append("--no-bpu")
                if args.model:
                    command.extend(("--model", str(args.model.resolve())))
                port = SerialPort()
                try:
                    bridge = Bridge(command, runtime)
                except BaseException:
                    port.close()
                    raise
                server.studio = Studio(bridge, port, record_dir)
            else:
                server.studio = Studio()
            try:
                print(f"Pocket Studio ({args.mode}) http://localhost:{server.server_port}", flush=True)
                server.serve_forever()
            finally:
                server.studio.close()
    except KeyboardInterrupt:
        return 0
    except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
        print(f"Pocket Studio: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
