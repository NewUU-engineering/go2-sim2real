#!/usr/bin/env python3
"""
autopilot.py - presses the rl_sar keys for you, at exact times, in SIMULATION ONLY.

Instead of you typing W/S/Q/E/Space with a stopwatch, this script starts rl_sar
inside a "virtual terminal" and types the keys of the L1 test into it on schedule.
You just watch the robot. Every run then has exactly the same timing, which makes
runs comparable (and the analysis cleaner).

Usage (from ~/go2-sim2real, with the venv active or not - it only needs plain Python):
  python behaviour_level/autopilot.py rlsim          # run A: rl_sar's own sim, scene_flat
  python behaviour_level/autopilot.py um             # run B: rl_real_go2 on 'lo' (start unitree_mujoco + logger first)
  python behaviour_level/autopilot.py rlsim --dry-run   # only print the timetable

While it runs:
  Space   = your emergency stop: all commands to 0 (your keys are still passed to rl_sar)
  Ctrl+C  = abort: sends Space, then closes rl_sar

SIMULATION ONLY: the 'um' mode always uses the network interface 'lo' (inside your laptop).
It never talks to a real robot. Real-robot runs are done by a human operator, later.
"""
import argparse
import os
import pty
import re
import select
import signal
import subprocess
import sys
import termios
import threading
import time
import tty

ROOT = os.path.expanduser("~/go2-sim2real")
RL_SAR = os.path.join(ROOT, "rl_sar")

# L1 timetable = L1_operator_sheet.md. t in seconds after the policy starts ('1').
L1 = [
    (3.0, "WWW", "forward", "vx 0.3"),
    (7.0, " ", "stop", "0"),
    (10.0, "SSS", "backward", "vx -0.3"),
    (14.0, " ", "stop", "0"),
    (17.0, "QQQQQ", "turn left on the spot", "yaw +0.5"),
    (21.0, " ", "stop", "0"),
    (24.0, "EEEEE", "turn right on the spot", "yaw -0.5"),
    (28.0, " ", "stop", "0"),
    (31.0, "WWQQQ", "arc left", "vx 0.2, yaw 0.3"),
    (35.0, " ", "stop", "0"),
]
END_T = 38.0
KEY_GAP = 0.15   # seconds between key presses (rl_sar reads one key every 50 ms)

MODES = {
    "rlsim": {"cmd": ["./cmake_build/bin/rl_sim_mujoco", "go2", "scene_flat"],
              "ready": "RL_Sim start", "reset_key": "R"},
    "um":    {"cmd": ["./cmake_build/bin/rl_real_go2", "lo"],
              "ready": "deactivated", "reset_key": None},
}


class Child:
    """rl_sar running in a virtual terminal; we see its output and can type into it."""

    def __init__(self, cmd):
        self.master, slave = pty.openpty()
        self.proc = subprocess.Popen(cmd, cwd=RL_SAR, stdin=slave, stdout=slave, stderr=slave,
                                     start_new_session=True)
        os.close(slave)
        self.buf = ""
        self.lock = threading.Lock()
        threading.Thread(target=self._pump, daemon=True).start()

    def _pump(self):
        while True:
            try:
                r, _, _ = select.select([self.master], [], [], 0.1)
                if r:
                    data = os.read(self.master, 4096)
                    if not data:
                        break
                    text = data.decode(errors="replace")
                    os.write(sys.stdout.fileno(), data)
                    with self.lock:
                        self.buf = (self.buf + text)[-20000:]
            except OSError:
                break
            if self.proc.poll() is not None:
                break

    def seen(self, text):
        with self.lock:
            return text in self.buf

    def seen_re(self, pattern):
        with self.lock:
            return re.search(pattern, self.buf) is not None

    def mark(self):
        """forget old output, so later checks only look at new messages"""
        with self.lock:
            self.buf = ""

    def type(self, keys):
        for k in keys:
            os.write(self.master, k.encode())
            time.sleep(KEY_GAP)

    def alive(self):
        return self.proc.poll() is None

    def stop(self):
        if self.alive():
            try:
                os.write(self.master, b" ")
                time.sleep(0.3)
                os.killpg(self.proc.pid, signal.SIGINT)
                self.proc.wait(timeout=5)
            except Exception:
                os.killpg(self.proc.pid, signal.SIGKILL)


def say(msg):
    sys.stdout.write(f"\r\n\033[1;33m[autopilot] {msg}\033[0m\r\n")
    sys.stdout.flush()


def wait_for(child, text, timeout, regex=False):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if (child.seen_re(text) if regex else child.seen(text)):
            return True
        if not child.alive():
            return False
        time.sleep(0.1)
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=MODES.keys(), help="rlsim = rl_sar's own sim, um = rl_real_go2 on lo (unitree_mujoco)")
    ap.add_argument("--dry-run", action="store_true", help="print the timetable and exit")
    a = ap.parse_args()
    m = MODES[a.mode]

    if a.dry_run:
        print("t=0 is the moment the policy starts ('1').")
        for t, keys, name, cmd in L1:
            print(f"  {t:5.1f} s  {name:24s} keys {keys!r:9s} -> {cmd}")
        print(f"  {END_T:5.1f} s  end: Space, then rl_sar is closed")
        return
    if not os.path.isdir(RL_SAR):
        sys.exit(f"{RL_SAR} not found")

    child = Child(m["cmd"])
    user_fd = sys.stdin.fileno()
    is_tty = os.isatty(user_fd)
    old = termios.tcgetattr(user_fd) if is_tty else None
    if is_tty:
        tty.setcbreak(user_fd)   # your keys go straight through; Ctrl+C still works
    stop = {"flag": False}

    def on_sigint(*_):
        stop["flag"] = True
    signal.signal(signal.SIGINT, on_sigint)

    def forward_user_keys():   # your keyboard still works: Space = emergency stop
        while not stop["flag"] and child.alive():
            r, _, _ = select.select([user_fd], [], [], 0.1)
            if r:
                k = os.read(user_fd, 1)
                if k == b" ":
                    say("YOU pressed Space: commands to 0")
                os.write(child.master, k)
    if is_tty:
        threading.Thread(target=forward_user_keys, daemon=True).start()

    try:
        say(f"starting {' '.join(m['cmd'])} - waiting until it is ready ...")
        if not wait_for(child, m["ready"], 40):
            say("rl_sar did not become ready (or closed). Look at the messages above.")
            return
        time.sleep(2.0)
        if m["reset_key"]:
            child.type(m["reset_key"])
        child.mark()
        child.type("0")
        say("stand up ('0') - waiting until it is fully up (two phases, ~3 s) ...")
        # rl_sar prints "Pre Getting up completed" (phase 1) and then "Getting up completed" (phase 2).
        # Only phase 2 means '1' will be accepted, so ignore the line that starts with "Pre".
        if not wait_for(child, r"(?<!Pre )Getting up completed", 15, regex=True):
            say("robot did not finish standing up in 15 s. Ctrl+C and try again.")
            while not stop["flag"]:
                time.sleep(0.2)
            return
        time.sleep(1.0)
        started = False
        for attempt in range(3):
            child.mark()
            child.type("1")
            if wait_for(child, "RL Controller", 3):
                started = True
                break
            say(f"policy did not start yet - pressing '1' again ({attempt + 2}/3)")
        if not started:
            say("the walking policy did not start (no 'RL Controller' line). Ctrl+C, then tell Claude what the terminal shows.")
            while not stop["flag"]:
                time.sleep(0.2)
            return
        t0 = time.monotonic()
        say("POLICY ON - t = 0.0 s. Just watch the robot. Space = emergency stop, Ctrl+C = abort.")
        for t, keys, name, cmd in L1:
            while time.monotonic() - t0 < t:
                if stop["flag"] or not child.alive():
                    raise KeyboardInterrupt
                time.sleep(0.02)
            child.type(keys)
            say(f"t = {time.monotonic() - t0:5.1f} s  {name:24s} ({cmd})")
        while time.monotonic() - t0 < END_T:
            if stop["flag"] or not child.alive():
                raise KeyboardInterrupt
            time.sleep(0.05)
        say("t = 38 s - test finished. Closing rl_sar.")
    except KeyboardInterrupt:
        say("aborted - sending Space and closing rl_sar. Use a NEW run name for the next try.")
    finally:
        stop["flag"] = True
        child.stop()
        if is_tty:
            termios.tcsetattr(user_fd, termios.TCSADRAIN, old)
    say("next: ./behaviour_level/save_run.sh <run name> \"notes\"   then   python behaviour_level/analyze_run.py runs/<run name>")


if __name__ == "__main__":
    main()
