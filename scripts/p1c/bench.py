"""Run one supervised P1-C capture from a fresh board-local directory."""

import argparse
import os
from pathlib import Path
import signal
import stat
import subprocess
import sys
import time


PORT = Path("/dev/ttyS1")
HERE = Path(__file__).resolve().parent
POLL_SECONDS = 0.05
DURATIONS = {"static": 25, "pitch": 19, "yaw": 19}
stop_signal = None


def request_stop(signum, _frame):
    global stop_signal
    stop_signal = signum


def check_stop():
    if stop_signal is not None:
        raise RuntimeError(f"interrupted by {signal.Signals(stop_signal).name}")


def check_uart_idle():
    owners = subprocess.run(["fuser", str(PORT)], capture_output=True, timeout=3)
    if owners.returncode != 1 or owners.stdout.strip() or owners.stderr.strip():
        raise RuntimeError(f"{PORT} busy or ownership check failed")


def check_uart():
    if not stat.S_ISCHR(PORT.stat().st_mode):
        raise RuntimeError(f"{PORT} is not a character device")
    consoles = Path("/proc/consoles").read_text().splitlines()
    cmdline = Path("/proc/cmdline").read_text().split()
    if (any(line.split()[:1] == [PORT.name] for line in consoles)
            or any(arg.split(",", 1)[0] == f"console={PORT.name}" for arg in cmdline)):
        raise RuntimeError(f"{PORT} is a kernel console")
    getty = subprocess.run(
        ["systemctl", "is-active", f"serial-getty@{PORT.name}.service"],
        capture_output=True, text=True, timeout=3,
    )
    if getty.returncode != 3 or getty.stdout.strip() != "inactive" or getty.stderr.strip():
        raise RuntimeError(f"serial-getty@{PORT.name}.service is active or its status is unknown")
    check_uart_idle()


def start_logged(command, filename, env=None):
    check_stop()
    with Path(filename).open("xb") as log:
        return subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log,
                                stderr=subprocess.STDOUT, start_new_session=True, env=env)


def stop_process(process, name):
    if process is None or process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        print(f"bench.py: {name} did not exit after SIGTERM", file=sys.stderr, flush=True)
        process.kill()
        process.wait()


def wait_for_ready(camera):
    deadline = time.monotonic() + 8
    while not Path("ready").is_file():
        check_stop()
        if camera.poll() is not None:
            raise RuntimeError(f"camera exited before ready ({camera.returncode})")
        if time.monotonic() >= deadline:
            raise RuntimeError("camera readiness timed out")
        time.sleep(POLL_SECONDS)
    settled = time.monotonic() + 0.5
    while time.monotonic() < settled:
        check_stop()
        if camera.poll() is not None:
            raise RuntimeError(f"camera exited during settling ({camera.returncode})")
        time.sleep(POLL_SECONDS)


def run_capture(args, camera_bin):
    camera = serial = None
    duration = DURATIONS[args.mode]
    env = dict(os.environ, P1C_SECONDS=str(duration))
    try:
        deadline = time.monotonic() + duration + 10
        camera = start_logged([str(camera_bin), "-s", "11"], "scene.log", env)
        wait_for_ready(camera)
        check_uart_idle()
        if camera.poll() is not None:
            raise RuntimeError(f"camera exited before serial start ({camera.returncode})")
        confirmation = ("--confirmed-909008" if args.confirmed_909008
                        else "--confirmed-fresh-909000")
        command = [sys.executable, "-B", str(HERE / "axis_probe.py"),
                   "--mode", args.mode, confirmation]
        if args.supervised_pitch:
            command.append("--supervised-pitch")
        if args.supervised_yaw:
            command.append("--supervised-yaw")
        serial = start_logged(command, "serial.log")
        while True:
            check_stop()
            serial_rc = serial.poll()
            camera_rc = camera.poll()
            if camera_rc is not None and serial_rc is None:
                raise RuntimeError(f"camera exited while serial was running ({camera_rc})")
            if camera_rc not in (None, 0):
                raise RuntimeError(f"camera failed ({camera_rc})")
            if serial_rc not in (None, 0):
                raise RuntimeError(f"serial failed ({serial_rc})")
            if camera_rc == 0 and serial_rc == 0:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError("capture timed out")
            time.sleep(POLL_SECONDS)
    finally:
        # Give the UART handler time to send its withdrawal before stopping the ISP.
        try:
            stop_process(serial, "serial")
        finally:
            stop_process(camera, "camera")

    if b"P1C_COMPLETE" not in Path("scene.log").read_bytes().splitlines():
        raise RuntimeError("camera completion marker missing")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--mode", choices=DURATIONS, required=True)
    confirmation = parser.add_mutually_exclusive_group(required=True)
    confirmation.add_argument("--confirmed-909008", action="store_true")
    confirmation.add_argument("--confirmed-fresh-909000", action="store_true")
    parser.add_argument("--supervised-pitch", action="store_true")
    parser.add_argument("--supervised-yaw", action="store_true")
    args = parser.parse_args(argv)
    if args.mode == "pitch" and not args.supervised_pitch:
        parser.error("pitch requires --supervised-pitch")
    if args.mode != "pitch" and args.supervised_pitch:
        parser.error("--supervised-pitch requires pitch mode")
    if args.mode == "yaw" and not args.supervised_yaw:
        parser.error("yaw requires --supervised-yaw")
    if args.mode != "yaw" and args.supervised_yaw:
        parser.error("--supervised-yaw requires yaw mode")

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    os.umask(0o077)
    camera_bin = (Path.cwd() / "../build/scene_probe").resolve()
    try:
        if any(Path.cwd().iterdir()):
            raise RuntimeError("run from an empty directory")
        if not camera_bin.is_file() or not os.access(camera_bin, os.X_OK):
            raise RuntimeError(f"camera executable unavailable at {camera_bin}")
        for name in ("axis_probe.py", "analyze_scene.py", "join_axis.py"):
            if not (HERE / name).is_file():
                raise RuntimeError(f"script missing: {name}")
        check_uart()
        run_capture(args, camera_bin)
        for name in ("analyze_scene.py", "join_axis.py"):
            check_stop()
            subprocess.run([sys.executable, "-B", str(HERE / name), "."], check=True)
        check_stop()
    except (OSError, RuntimeError, subprocess.SubprocessError) as error:
        print(f"bench.py: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
