"""Exercise the real epoll loop on a private PTY, never a physical device."""
import binascii
import csv
import json
import os
from pathlib import Path
import pty
import select
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import unittest


def with_crc(body):
    return body + binascii.crc_hqx(body, 0).to_bytes(2, "big")


HOLD = with_crc(bytes.fromhex("a95b0000900000900000080000") + bytes(25))
REPLY = with_crc(bytes.fromhex("b59a26001900") + bytes(18))
ATT_YAW = with_crc(REPLY[:16] + struct.pack("<h", 520) + REPLY[18:-2])
LIMIT_REPLY = with_crc(REPLY[:22] + struct.pack("<h", 520))


def rates(frame):
    return tuple(struct.unpack_from("<h", frame, offset)[0] for offset in (5, 8, 11))


class WorkerTest(unittest.TestCase):
    def run_peer(self, scenario):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            master, slave = pty.openpty()
            started = time.monotonic()
            dual = scenario in ("dual_cancel", "soft_limit")
            simulation = dual or scenario in ("cancel","active_silent","active_protection")
            flag = {"dual_cancel": "--pty-dual-cancel", "soft_limit": "--pty-soft-limit"}.get(
                scenario, "--pty-cancel" if simulation else "--pty")
            withholding = False
            replies = []
            frames, buf = [], b""
            try:
                with subprocess.Popen([EXE,flag,str(slave)], cwd=tmp, pass_fds=(slave,)) as task:
                    deadline = time.monotonic()+4
                    while task.poll() is None and time.monotonic()<deadline:
                        if not select.select([master],[],[],0.02)[0]:
                            continue
                        buf += os.read(master,4096)
                        while len(buf)>=40:
                            frame,buf=buf[:40],buf[40:]
                            self.assertEqual(frame,with_crc(frame[:-2]))
                            frames.append(frame)
                            if scenario=="disconnect" and len(frames)==4:
                                os.close(master)
                                master=None
                                break
                            if scenario=="active_silent" and frame!=HOLD:
                                withholding=True
                            if withholding or (scenario=="silent" and len(frames)>3):
                                continue
                            if (scenario=="protection" and len(frames)==5) or (
                                    scenario=="active_protection" and frame!=HOLD):
                                reply = with_crc(REPLY[:4]+bytes([7])+REPLY[5:-2])
                            elif scenario=="crc" and len(frames)==6:
                                reply = REPLY[:-1]+bytes([REPLY[-1]^1])
                            elif scenario=="soft_limit":
                                reply = LIMIT_REPLY if frame!=HOLD else ATT_YAW
                            else:
                                reply = REPLY
                            self.assertEqual(os.write(master,reply),len(reply))
                            replies.append(reply)
                        if master is None:
                            break
                    code=task.wait(timeout=12 if os.environ.get("POCKET_ASAN") == "1" else 2)
            finally:
                if master is not None:
                    os.close(master)
                os.close(slave)
            # A sanitizer startup failure can occur before the worker owns
            # the PTY. Preserve the first failure instead of opening missing CSVs.
            if os.environ.get("POCKET_PTY_ARTIFACTS"):
                target = Path(os.environ["POCKET_PTY_ARTIFACTS"]) / scenario
                shutil.copytree(root, target)
                (target/"wire.bin").write_bytes(b"".join(frames)+buf)
                (target/"exit.log").write_text(f"worker_exit={code}\n")
            self.assertTrue((root/"run.json").is_file(),
                            f"{scenario}: worker exited {code} before writing run.json")
            self.assertFalse(buf)
            status=json.loads((root/"run.json").read_text())["status"]
            def records(name):
                with (root/name).open(newline="") as f:
                    return list(csv.DictReader(f))
            tx,rx,events=map(records,("tx.csv","rx.csv","events.csv"))
            self.assertEqual(frames,[bytes.fromhex(t["hex"]) for t in tx])
            self.assertGreaterEqual(len(frames),3)
            self.assertEqual(code, 0 if scenario in ("hold", "cancel", "crc") or dual else 1)
            if not simulation:
                self.assertTrue(all(f==HOLD for f in frames))
            elif not dual:
                self.assertTrue(all(rates(f)==(0,5,0) for f in frames if f!=HOLD))
            print(scenario,status,"tx",len(tx),"rx",len(rx))
            if scenario in ("active_silent","active_protection"):
                self.assertTrue(any(f!=HOLD for f in frames))
                timed_out=scenario=="active_silent"
                self.assertEqual(status,"feedback_timeout" if timed_out else "unsafe_feedback")
                cutoff=int(rx[-1]["rx_ns"])+(30_000_000 if timed_out else 0)
                self.assertGreaterEqual(int(events[-1]["time_ns"]),cutoff)
                self.assertFalse(any(bytes.fromhex(r["hex"])!=HOLD and int(r["before_ns"])>=cutoff
                                     for r in tx))
                print(scenario,"new_nonzero",0)
                return
            if scenario in ("silent","disconnect","protection"):
                self.assertNotEqual(code,0)
                self.assertIn(status,{"silent":["feedback_timeout"],"disconnect":["hangup","rx_disconnect","write_error"],
                                      "protection":["unsafe_feedback"]}[scenario])
                return
            self.assertEqual(status,"ok")
            self.assertEqual((root/"rx.bin").read_bytes(),b"".join(replies))
            self.assertEqual([bytes.fromhex(r["hex"]) for r in rx],
                             [r for r in replies if r==with_crc(r[:-2])])
            self.assertEqual([e["event"] for e in events[-3:]],["loop_done","close","save_begin"])
            self.assertLessEqual(int(events[-3]["time_ns"]),int(events[-1]["time_ns"]))
            if scenario=="crc":
                self.assertEqual(len(tx)-len(rx),1)
                self.assertIn("bad_crc",[e["event"] for e in events])
            elif scenario=="cancel" or dual:
                event = "soft_limit" if scenario=="soft_limit" else "sim_cancel"
                t, = [int(e["time_ns"]) for e in events if e["event"]==event]
                post=[r for r in tx if int(r["before_ns"])>=t]
                motion = [rates(f) for f in frames if f!=HOLD]
                self.assertTrue(motion)
                if dual:
                    for roll,pitch,yaw in motion:
                        self.assertEqual(roll,0)
                        self.assertTrue(0<pitch<=5 and 0<yaw<=7)
                if scenario=="soft_limit":
                    limit, = [r for r in rx if bytes.fromhex(r["hex"])==LIMIT_REPLY]
                    self.assertLessEqual(int(limit["rx_ns"]),t)
                    self.assertTrue(all(f==HOLD for f in frames[int(limit["seq"])+1:]))
                    print("soft_limit_seconds",round(time.monotonic()-started,3))
                self.assertGreater(len(post),0)
                self.assertTrue(all(bytes.fromhex(r["hex"])==HOLD for r in post))
                elapsed=int(post[0]["tx_end_ns"])-t
                self.assertLessEqual(elapsed,20_000_000)
                label = "soft_limit_to_hold_ns" if scenario=="soft_limit" else "cancel_to_hold_ns"
                print(label,elapsed,"new_nonzero",0)
            else:
                self.assertEqual(len(tx),len(rx))
                self.assertGreaterEqual(len(tx),50)

    def test_worker(self):
        started = time.monotonic()
        for scenario in ["hold","cancel","crc","silent","disconnect","protection",
                         "active_silent","active_protection","dual_cancel","soft_limit"]:
            with self.subTest(scenario=scenario):
                self.run_peer(scenario)
        elapsed = time.monotonic()-started
        print("worker_seconds",round(elapsed,3))
        self.assertLess(elapsed,90 if os.environ.get("POCKET_ASAN") == "1" else 8)


if __name__=="__main__":
    EXE=str(Path(sys.argv.pop(1)).resolve())
    unittest.main()
