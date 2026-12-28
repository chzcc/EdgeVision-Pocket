"""Fixed, supervised XF-A5 P1-C bench capture on X5 UART1."""

import argparse
import binascii
import csv
from pathlib import Path
import signal
from statistics import median
import struct
import subprocess
import sys
import time


PORT = "/dev/ttyS1"
PERIOD_NS = 10_000_000
FEEDBACK_NS = 30_000_000
MEDIAN_WINDOW_NS = 100_000_000
REPLY_BYTES = 26
HEADER = ("seq,tx_ns,rx_ns,phase,cycle,pitch_cmd,cam_roll,cam_pitch,cam_yaw,"
          "mtr_pitch,mtr_roll,mtr_yaw").split(",")
CAM_ROLL, CAM_PITCH, MTR_PITCH, MTR_YAW = 0, 1, 3, 5
# Raw angles are hundredths of a degree.
LEVEL_LIMIT = 500
YAW_LIMIT = 300
PITCH_LIMIT = 500
PITCH_EXCURSION = 250
YAW_EXCURSION = 300
MIN_RESPONSE = 20
RETURN_TOLERANCE = 30


class ProbeAbort(RuntimeError):
    pass


def crc(body):
    return binascii.crc_hqx(body, 0).to_bytes(2, "big")


def request(pitch_cmd, yaw_control, yaw_cmd=0):
    # Same control and go_zero bits throughout, with no one-shot command.
    # codec.cpp writes control at 4 + 3*i and the signed LE rate at 5 + 3*i.
    # Pitch occupies 8..9 and yaw 11..12, in units of 0.1 deg/s.
    body = (bytes.fromhex("a95b000090000090") + struct.pack("<h", pitch_cmd)
            + bytes((yaw_control,)) + struct.pack("<h", yaw_cmd) + bytes(25))
    return body + crc(body)


def decode(reply):
    if len(reply) != REPLY_BYTES or reply[:2] != b"\xb5\x9a":
        raise ProbeAbort("incomplete response or invalid frame header")
    if crc(reply[:-2]) != reply[-2:]:
        raise ProbeAbort("feedback CRC mismatch")
    if reply[2] != 0x26 or reply[3] != 0:
        raise ProbeAbort("unexpected firmware or hardware error")
    if (reply[4] & 0x0F) != 0x09 or (reply[5] & 7) == 2:
        raise ProbeAbort("expected upright mounting, manual mode 4 and no rejected command")
    return struct.unpack_from("<6h", reply, 12)


def schedule(mode):
    if mode == "static":
        yield "baseline", 0, 0, 2000
        return
    yield "baseline", 0, 0, 200
    for cycle in range(1, 6):
        yield "positive", cycle, 30, 40
        yield "hold_pos", cycle, 0, 60
        yield "negative", cycle, -30, 40
        yield "hold_neg", cycle, 0, 80
    yield "final", 0, 0, 100


def check_angles(angles, initial, mode="pitch"):
    if (mode == "yaw" and initial is not None
            and abs(angles[MTR_YAW] - initial[MTR_YAW]) > YAW_EXCURSION):
        raise ProbeAbort("yaw excursion exceeds 3.0 degrees from the initial position")
    if abs(angles[MTR_YAW]) >= YAW_LIMIT or abs(angles[MTR_PITCH]) >= PITCH_LIMIT:
        raise ProbeAbort("encoder yaw or pitch outside the bench limits")
    if initial is None:
        if abs(angles[CAM_ROLL]) > LEVEL_LIMIT or abs(angles[CAM_PITCH]) > LEVEL_LIMIT:
            raise ProbeAbort("initial camera roll or pitch is more than 5 degrees from level")
    elif any(abs(angles[axis] - initial[axis]) > PITCH_EXCURSION for axis in (CAM_PITCH, MTR_PITCH)):
        raise ProbeAbort("pitch excursion exceeds 2.5 degrees from the initial position")


def settled_angle(samples, boundary):
    values = [angle for stamp, angle in samples if boundary - MEDIAN_WINDOW_NS <= stamp < boundary]
    if len(values) < 5:
        raise ProbeAbort("insufficient feedback in the 100 ms first-pair measurement window")
    return median(values)


def exchange(port, raw, packet, now):
    sent = port.write(packet)
    tx_ns = now()
    raw.write(packet[:sent])
    if sent != len(packet):
        raise ProbeAbort("short UART write")
    reply = port.read(REPLY_BYTES)
    rx_ns = now()
    raw.write(reply)
    if len(reply) < REPLY_BYTES or rx_ns - tx_ns >= FEEDBACK_NS:
        raise ProbeAbort("feedback timeout")
    return tx_ns, rx_ns, reply


def check_stop(stopped):
    if stopped():
        raise ProbeAbort("interrupted")


def capture(port, raw, table, mode, yaw_control, stopped, *,
            now=time.monotonic_ns, sleep=time.sleep):
    """Run the fixed experiment and append the unconditional exit hold to the binary log."""
    if mode not in ("static", "pitch", "yaw") or yaw_control not in (0x00, 0x08):
        raise ValueError("invalid bench profile")
    yaw_mode = mode == "yaw"
    # XF(A5) yaw lock angular-velocity mode uses control byte 0x90 while preserving go_zero bit 3.
    wire_yaw_control = (0x90 | yaw_control) if yaw_mode else yaw_control
    hold = request(0, wire_yaw_control)
    feedback_axis = MTR_YAW if yaw_mode else MTR_PITCH
    try:
        writer = csv.writer(table)
        writer.writerow([*HEADER, "yaw_cmd"] if yaw_mode else HEADER)
        due = boundary = now()
        seq = 0
        last_rx = initial = reference = positive = None
        for phase, cycle, command, ticks in schedule(mode):
            boundary += ticks * PERIOD_NS
            pitch_cmd, yaw_cmd = (0, command) if yaw_mode else (command, 0)
            packet = request(pitch_cmd, wire_yaw_control, yaw_cmd) if command else hold
            samples = []
            while due < boundary:
                check_stop(stopped)
                ts = now()
                if ts < due:
                    sleep((due - ts) / 1e9)
                    continue
                if ts >= boundary:
                    break
                if last_rx is not None and ts - last_rx >= FEEDBACK_NS:
                    raise ProbeAbort("feedback expired before the next write")
                waiting = port.in_waiting
                if waiting:
                    raw.write(port.read(waiting))
                    raise ProbeAbort("unexpected UART bytes before request")
                check_stop(stopped)
                tx_ns, rx_ns, reply = exchange(port, raw, packet, now)
                check_stop(stopped)
                angles = decode(reply)
                row = (seq, tx_ns, rx_ns, phase, cycle, pitch_cmd, *angles)
                writer.writerow((*row, yaw_cmd) if yaw_mode else row)
                check_angles(angles, initial, mode)
                if initial is None:
                    initial = angles
                seq += 1
                samples.append((rx_ns, angles[feedback_axis]))
                last_rx = rx_ns
                # Advance to the first future slot, without replaying missed ticks.
                due += ((rx_ns - due) // PERIOD_NS + 1) * PERIOD_NS
            if not samples:
                raise ProbeAbort(f"no feedback samples in phase {phase}")
            if mode == "static" or cycle > 1:
                continue
            if phase == "baseline":
                reference = settled_angle(samples, boundary)
            elif phase == "hold_pos":
                positive = settled_angle(samples, boundary) - reference
                if abs(positive) < MIN_RESPONSE:
                    raise ProbeAbort(f"first positive pulse produced no measurable {mode} response")
            elif phase == "hold_neg":
                residual = settled_angle(samples, boundary) - reference
                negative = residual - positive
                if abs(negative) < MIN_RESPONSE or positive * negative >= 0:
                    raise ProbeAbort(f"first negative pulse produced no measurable opposing {mode} response")
                if abs(residual) > RETURN_TOLERANCE:
                    raise ProbeAbort(f"first {mode} pair did not return within 0.30 degrees of baseline")
        while now() < boundary:
            check_stop(stopped)
            sleep(max(0, boundary - now()) / 1e9)
        check_stop(stopped)
    finally:
        failed = sys.exc_info()[0] is not None
        try:
            _, _, reply = exchange(port, raw, hold, now)
            decode(reply)
        except (OSError, ProbeAbort) as exc:
            if not failed:
                raise
            print(f"exit hold could not be verified: {exc}", file=sys.stderr)
    check_stop(stopped)


def check_uart_owner():
    if subprocess.run(["fuser", PORT], check=False).returncode != 1:
        raise ProbeAbort("UART1 is in use or the ownership check is unavailable")
    args = Path("/proc/cmdline").read_text().split()
    if any(arg.split(",", 1)[0] == "console=ttyS1" for arg in args):
        raise ProbeAbort("UART1 is configured as a serial console")
    if subprocess.run(["systemctl", "is-active", "--quiet", "serial-getty@ttyS1"],
                      check=False).returncode != 3:
        raise ProbeAbort("could not verify that the UART1 serial getty is inactive")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--mode", choices=("static", "pitch", "yaw"), required=True)
    profile = parser.add_mutually_exclusive_group(required=True)
    profile.add_argument("--confirmed-909008", action="store_true",
                         help="confirmed previous roll/pitch/yaw control bytes 90 90 08")
    profile.add_argument("--confirmed-fresh-909000", action="store_true",
                         help="confirmed fresh gimbal power cycle with no intervening controller")
    parser.add_argument("--supervised-pitch", action="store_true",
                        help="operator is on site, with a fixed bench and independent power cutoff")
    parser.add_argument("--supervised-yaw", action="store_true",
                        help="operator is on site, with a fixed bench and independent power cutoff")
    args = parser.parse_args(argv)
    if args.mode == "pitch" and not args.supervised_pitch:
        parser.error("pitch requires --supervised-pitch")
    if args.mode == "yaw" and not args.supervised_yaw:
        parser.error("yaw requires --supervised-yaw")
    if args.supervised_yaw and args.mode != "yaw":
        parser.error("--supervised-yaw requires yaw mode")
    if args.mode == "yaw" and args.supervised_pitch:
        parser.error("--supervised-pitch requires pitch mode")
    if not sys.platform.startswith("linux"):
        parser.error("the bench capture is available only on Linux X5 UART1")

    interrupted = 0

    def stop(signum, _frame):
        nonlocal interrupted
        interrupted = signum

    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, stop)
    try:
        check_uart_owner()
        check_stop(lambda: interrupted)
        import serial

        with open("serial.bin", "xb") as raw, open("serial.csv", "x", newline="") as table:
            with serial.Serial(PORT, baudrate=115200, bytesize=serial.EIGHTBITS,
                               parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                               timeout=FEEDBACK_NS / 1e9, write_timeout=0, exclusive=True,
                               xonxoff=False, rtscts=False, dsrdtr=False) as port:
                if port.in_waiting or port.out_waiting:
                    raise ProbeAbort("unexpected pending UART traffic at startup")
                capture(port, raw, table, args.mode, 0x08 if args.confirmed_909008 else 0x00,
                        lambda: interrupted)
    except (OSError, ImportError, ProbeAbort) as exc:
        print(f"axis probe stopped: {exc}", file=sys.stderr)
        return 128 + interrupted if interrupted else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
