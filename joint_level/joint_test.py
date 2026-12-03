"""Joint-level sim2real test for the Unitree Go2 (Part A).

With the body held still (fixed in the simulator, on a support for the real
robot), each joint of the chosen leg gets steps of +/-0.2 rad and sines of
0.15 rad at 0.5, 1, 2 and 4 Hz around a home pose. The same program drives
Unitree's MuJoCo simulator and the real robot; every control step is logged
with go2_log.

  Simulator:  python3 joint_test.py --sim --leg FR
  Real robot: python3 joint_test.py --iface enp3s0 --leg FR

Ctrl+C at any time switches all motors to damping and stops.
"""
import argparse
import os
import sys
import time

import numpy as np

from go2_log import JOINTS, LEGS, N, Logger

DT = 0.002  # 500 Hz command rate
# Home pose: Unitree's Go2 standing pose (rl_sar / unitree_rl_gym), motor order FR, FL, RR, RL.
HOME = np.array([-0.1, 0.8, -1.5, 0.1, 0.8, -1.5, -0.1, 1.0, -1.5, 0.1, 1.0, -1.5])
# Joint limits from Unitree's Go2 model (unitree_mujoco/unitree_robots/go2/go2.xml), 0.1 rad margin.
LOW = np.array([-1.0472, -1.5708, -2.7227] * 2 + [-1.0472, -0.5236, -2.7227] * 2) + 0.1
HIGH = np.array([1.0472, 3.4907, -0.83776] * 2 + [1.0472, 4.5379, -0.83776] * 2) - 0.1
STEP = 0.2            # rad
SINE_AMP = 0.15       # rad
SINE_FREQS = (0.5, 1.0, 2.0, 4.0)  # Hz
MAX_ERROR = 0.8       # rad; a bigger tracking error means something is blocked: abort
STALE_STATE = 0.1     # s without a LowState message: abort
DAMP_KD = 1.0         # damping used to stop


def build_trajectory(joints, start, dt=DT):
    """Return (labels, targets) for every control step: ramp to HOME, then the tests."""
    labels, targets = [], []

    def hold(label, q, seconds):
        for _ in range(round(seconds / dt)):
            labels.append(label)
            targets.append(q.copy())

    n = round(3.0 / dt)  # 3 s smooth ramp from wherever the legs are
    for k in range(1, n + 1):
        a = 0.5 - 0.5 * np.cos(np.pi * k / n)
        labels.append("ramp")
        targets.append((1 - a) * start + a * HOME)
    hold("home", HOME, 1.0)

    for j in joints:
        name = JOINTS[j]
        for sign, kind in ((1, "step+"), (-1, "step-")):
            hold(f"{name}/rest", HOME, 1.0)
            q = HOME.copy()
            q[j] += sign * STEP
            hold(f"{name}/{kind}", q, 1.5)
        for f in SINE_FREQS:
            hold(f"{name}/rest", HOME, 1.0)
            for k in range(round(max(2.0, 3.0 / f) / dt)):
                q = HOME.copy()
                q[j] += SINE_AMP * np.sin(2 * np.pi * f * k * dt)
                labels.append(f"{name}/sine_{f:g}Hz")
                targets.append(q)
        hold(f"{name}/rest", HOME, 1.0)
    return labels, np.clip(np.array(targets), LOW, HIGH)


def leg_joints(leg):
    legs = LEGS if leg == "all" else (leg,)
    return [3 * LEGS.index(l) + i for l in legs for i in range(3)]


def release_builtin_controller():
    """Real robot only: switch off Unitree's walking controller so joint commands are obeyed."""
    from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
    from unitree_sdk2py.go2.sport.sport_client import SportClient

    sport, switcher = SportClient(), MotionSwitcherClient()
    for client in (sport, switcher):
        client.SetTimeout(5.0)
        client.Init()
    _, result = switcher.CheckMode()
    while result is None or result["name"]:
        if result is None:  # no answer: never send joint commands while the walking controller may still be on
            sys.exit("The robot's motion switcher did not answer. Is it a Go2 EDU, connected on this interface?")
        sport.StandDown()
        switcher.ReleaseMode()
        time.sleep(1)
        _, result = switcher.CheckMode()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    where = p.add_mutually_exclusive_group(required=True)
    where.add_argument("--sim", action="store_true", help="Unitree's MuJoCo simulator (network lo, domain 1)")
    where.add_argument("--iface", help="network interface connected to the real Go2, e.g. enp3s0")
    p.add_argument("--leg", default="FR", choices=list(LEGS) + ["all"], help="leg to test (default FR)")
    p.add_argument("--kp", type=float, default=40.0, help="stiffness of the deployed HIMLoco policy (default 40)")
    p.add_argument("--kd", type=float, default=1.0, help="damping of the deployed HIMLoco policy (default 1)")
    p.add_argument("--out", help="CSV path (default logs/<sim|real>_<leg>_<time>.csv)")
    p.add_argument("--dry-run", action="store_true", help="only print the plan and its duration")
    args = p.parse_args()

    joints = leg_joints(args.leg)
    labels, _ = build_trajectory(joints, HOME)
    print(f"Testing {[JOINTS[j] for j in joints]} at kp={args.kp}, kd={args.kd}: {len(labels) * DT:.0f} s")
    if args.dry_run:
        return

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC

    if args.sim:
        ChannelFactoryInitialize(1, "lo")
    else:
        ChannelFactoryInitialize(0, args.iface)

    latest = {"state": None, "time": 0.0}

    def on_state(msg):
        latest["state"], latest["time"] = msg, time.monotonic()

    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(on_state)  # no queue: the callback always gets the newest message
    pub = ChannelPublisher("rt/lowcmd", LowCmd_)
    pub.Init()

    print("Waiting for the robot's state...")
    deadline = time.monotonic() + 5
    while latest["state"] is None:
        if time.monotonic() > deadline:
            sys.exit("No LowState received. Is the simulator running / the robot connected on this interface?")
        time.sleep(0.05)

    if not args.sim:
        print("Switching off the built-in controller...")
        release_builtin_controller()
        input("Built-in controller off. Put the robot on the support, check the legs swing clear, everyone 2 m back. Press Enter to start.")
    else:
        input("Press Enter to start.")

    cmd = unitree_go_msg_dds__LowCmd_()
    cmd.head[0], cmd.head[1], cmd.level_flag, cmd.gpio = 0xFE, 0xEF, 0xFF, 0
    for i in range(20):  # 20 motor slots in the message; only the first 12 exist on the Go2
        m = cmd.motor_cmd[i]
        m.mode, m.q, m.dq, m.kp, m.kd, m.tau = 0x01, 0.0, 0.0, 0.0, 0.0, 0.0
    crc = CRC()

    def send(q, kp, kd):
        for i in range(N):
            m = cmd.motor_cmd[i]
            m.q, m.kp, m.kd = float(q[i]), kp, kd
        cmd.crc = crc.Crc(cmd)
        pub.Write(cmd)

    start = np.array([latest["state"].motor_state[i].q for i in range(N)])
    labels, targets = build_trajectory(joints, start)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    out = args.out or os.path.join("logs", f"{'sim' if args.sim else 'real'}_{args.leg}_{stamp}.csv")
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    log = Logger(out)

    reason = "finished"
    next_t = time.perf_counter()
    try:
        for label, q in zip(labels, targets):
            state = latest["state"]
            if time.monotonic() - latest["time"] > STALE_STATE:
                reason = "lost the robot's state"
                break
            measured = np.array([state.motor_state[i].q for i in range(N)])
            if label != "ramp" and np.max(np.abs(measured - q)) > MAX_ERROR:
                reason = f"tracking error above {MAX_ERROR} rad ({label})"
                break
            send(q, args.kp, args.kd)
            log.write(label, state, cmd)
            next_t += DT
            time.sleep(max(0.0, next_t - time.perf_counter()))
    except KeyboardInterrupt:
        reason = "stopped with Ctrl+C"
    finally:
        print(f"{reason}: switching to damping.")
        for _ in range(round(2.0 / DT)):  # 2 s of damping so the legs settle slowly
            send(np.zeros(N), 0.0, DAMP_KD)
            time.sleep(DT)
        log.close()
        print(f"Log saved to {out}")


if __name__ == "__main__":
    main()
