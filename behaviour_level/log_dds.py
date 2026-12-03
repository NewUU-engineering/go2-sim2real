#!/usr/bin/env python3
"""
log_dds.py - LISTEN-ONLY logger for the Unitree Go2 (simulator or real robot).

It subscribes to the robot's state topics and writes them to a CSV file.
It NEVER sends commands, so it can't move the robot.

The same script works in two places, which is the point:
  * unitree_mujoco simulator:  python log_dds.py --iface lo   --out runs/xxx/dds.csv
  * real Go2 (Ethernet cable): python log_dds.py --iface enp3s0 --out runs/xxx/dds.csv
So sim and real logs have exactly the same columns.

Topics read:
  rt/lowstate        joints (q, dq, tau_est), IMU (quaternion, gyro, accel), foot forces
  rt/sportmodestate  base position + velocity. Only the SIMULATOR publishes it while
                     rl_sar is in control. On the real robot it stops when sport mode is
                     off, so those columns stay empty (NaN). That is expected.

Time column t_mono uses the same clock (CLOCK_MONOTONIC) as rl_sar's patched CSV logger
(std::chrono::steady_clock). Run both on the SAME computer and their rows line up.

Stop with Ctrl+C. Rows are written while running, so nothing is lost if it stops early.
"""
import argparse
import csv
import math
import os
import signal
import sys
import threading
import time

try:
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_, SportModeState_
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.topic import Topic
    from cyclonedds.sub import DataReader
    from cyclonedds.qos import Qos, Policy
except ImportError:
    sys.exit("unitree_sdk2py is not installed in this Python environment.\n"
             "Activate the venv first:  source ~/go2-sim2real/.venv/bin/activate")

N = 12  # Go2 joints, Unitree order: FR(hip,thigh,calf) FL RR RL


def header():
    cols = ["t_mono", "tick"]
    cols += [f"q_{i}" for i in range(N)]
    cols += [f"dq_{i}" for i in range(N)]
    cols += [f"tau_est_{i}" for i in range(N)]
    cols += ["quat_w", "quat_x", "quat_y", "quat_z",
             "gyro_x", "gyro_y", "gyro_z", "acc_x", "acc_y", "acc_z"]
    cols += [f"foot_force_{i}" for i in range(4)]
    cols += ["base_px", "base_py", "base_pz", "base_vx_world", "base_vy_world", "base_vz_world"]
    return cols


SPORT_STALE_S = 0.1  # s; older sportmodestate data is treated as missing


class Logger:
    """Keeps only the NEWEST message of each topic.

    The readers use History KeepLast(1): if Python is busy, older messages are dropped inside
    DDS instead of piling up in a queue. (The SDK's own subscriber queues every message and hands
    them to Python one by one; under load that built up a backlog of several seconds, so rows
    were written with stale data.)
    """

    def __init__(self, domain):
        qos = Qos(Policy.History.KeepLast(1), Policy.Reliability.BestEffort)
        dp = DomainParticipant(domain)
        self.r_low = DataReader(dp, Topic(dp, "rt/lowstate", LowState_), qos=qos)
        self.r_sport = DataReader(dp, Topic(dp, "rt/sportmodestate", SportModeState_), qos=qos)
        self.low = None      # latest LowState_
        self.sport = None    # latest SportModeState_
        self.low_count = 0
        self.sport_count = 0
        self.sport_time = 0.0  # time.monotonic() when the newest SportModeState_ arrived

    def poll(self):
        for s in self.r_low.take(N=64):
            self.low = s
            self.low_count += 1
        for s in self.r_sport.take(N=64):
            self.sport = s
            self.sport_count += 1
            self.sport_time = time.monotonic()

    def row(self):
        self.poll()
        low, sport = self.low, self.sport
        if low is None:
            return None
        ms = low.motor_state
        imu = low.imu_state
        r = [f"{time.monotonic():.4f}", low.tick]
        r += [f"{ms[i].q:.5f}" for i in range(N)]
        r += [f"{ms[i].dq:.5f}" for i in range(N)]
        r += [f"{ms[i].tau_est:.4f}" for i in range(N)]
        r += [f"{v:.6f}" for v in imu.quaternion]          # w, x, y, z
        r += [f"{v:.5f}" for v in imu.gyroscope]
        r += [f"{v:.5f}" for v in imu.accelerometer]
        r += [str(v) for v in low.foot_force]
        # Real robot: sport mode publishes until rl_real_go2 switches it off, then stops.
        # Never repeat that last (stale) velocity for the rest of the run: write NaN instead.
        if sport is not None and time.monotonic() - self.sport_time < SPORT_STALE_S:
            r += [f"{v:.5f}" for v in sport.position]
            r += [f"{v:.5f}" for v in sport.velocity]
        else:
            r += ["nan"] * 6
        return r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iface", required=True, help="network interface: 'lo' for the simulator, e.g. 'enp3s0' for the robot cable")
    ap.add_argument("--domain", type=int, default=0, help="DDS domain id (real Go2 = 0; we also run the sim on 0)")
    ap.add_argument("--rate", type=float, default=200.0, help="rows per second written to the CSV (default 200)")
    ap.add_argument("--out", required=True, help="output CSV path, e.g. runs/2026-11-26_um_L1/dds.csv")
    args = ap.parse_args()

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    if os.path.exists(args.out):
        sys.exit(f"{args.out} already exists. Use a new run folder so old results are kept.")

    ChannelFactoryInitialize(args.domain, args.iface)   # sets up the network interface (lo / Ethernet)
    lg = Logger(args.domain)

    stop = {"flag": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))

    print(f"[log_dds] listening on iface={args.iface} domain={args.domain} (listen-only, sends nothing)")
    t0 = time.monotonic()
    while lg.low is None and not stop["flag"]:
        lg.poll()
        if time.monotonic() - t0 > 10:
            sys.exit("[log_dds] No rt/lowstate after 10 s. Is the simulator/robot running, "
                     "on the same --iface and --domain? (see guide, 'Errors')")
        time.sleep(0.05)
    print("[log_dds] receiving rt/lowstate - logging. Press Ctrl+C to stop.")

    period = 1.0 / args.rate
    rows = 0
    next_t = time.monotonic()
    with open(args.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header())
        while not stop["flag"]:
            r = lg.row()
            if r is not None:
                w.writerow(r)
                rows += 1
                if rows % int(args.rate) == 0:
                    f.flush()
                if rows % int(args.rate * 5) == 0:
                    print(f"[log_dds] {rows / args.rate:6.1f} s logged | lowstate msgs {lg.low_count} | sportmodestate msgs {lg.sport_count}")
            next_t += period
            time.sleep(max(0.0, next_t - time.monotonic()))
    print(f"[log_dds] stopped. {rows} rows -> {args.out}")
    if lg.sport_count == 0:
        print("[log_dds] note: no rt/sportmodestate received -> base velocity columns are NaN "
              "(normal on the real robot with sport mode off).")


if __name__ == "__main__":
    main()
