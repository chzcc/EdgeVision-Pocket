"""Secondary diagnostic only. Never replace a failed CTest result with this run."""
from pathlib import Path
import re
import subprocess
import sys

STARTUP = re.compile(r"FATAL: ThreadSanitizer: unexpected memory mapping 0x[0-9a-f]+-0x[0-9a-f]+\n?")
CASES = ["missing_config", "unknown_axis", "calibration_mismatch", "simulation", "bad_sample"]


def diagnose(directory):
    fixture = str(Path("tests/fixtures/uart-motion.log").resolve())
    tests = [(case, [directory/"test_replay", case, fixture]) for case in CASES]
    tests.extend([("replay_cli", [directory/"pocket_replay", fixture]),
                  ("missing_file", [directory/"pocket_replay", fixture + ".absent"])])
    for name, argv in tests:
        for attempt in range(1, 65):
            p = subprocess.run(argv, capture_output=True, text=True, timeout=8)
            print(name, attempt, "exit", p.returncode, p.stdout.strip(), p.stderr.strip(), flush=True)
            if p.returncode == 66 and not p.stdout and STARTUP.fullmatch(p.stderr):
                continue
            if name == "missing_file":
                ok = p.returncode == 2 and not p.stdout and p.stderr.strip() == "Expected a regular offline log file"
            else:
                ok = p.returncode == 0 and not p.stderr and "serial_open_attempts=0 motion_commands=0" in p.stdout
                if name == "replay_cli":
                    ok = ok and "frames=6 simulated_span_ms=50" in p.stdout
            if not ok:
                raise RuntimeError(f"first non-layout outcome failed: {name}")
            print(f"EXECUTED {name} startup_failures={attempt-1}")
            break
        else:
            raise RuntimeError(f"could not initialize TSan: {name}")


if __name__ == "__main__":
    diagnose(Path(sys.argv[1]).resolve())
