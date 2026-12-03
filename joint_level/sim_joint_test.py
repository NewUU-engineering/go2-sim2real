"""Simulator baseline for the joint tests: pure MuJoCo, no DDS, no real-time loop.

Runs the same trajectory as joint_test.py on Unitree's Go2 model with the body
fixed (or hanging, scene_hung.xml), stepping the physics in lockstep with the
500 Hz commands. The PD law runs at every physics step, like the motor driver on
the robot. Because nothing waits on the wall clock, the result has no software
delay and is the same on every computer. It writes the same log format as
joint_test.py.

  python sim_joint_test.py ~/go2-sim2real/unitree_mujoco/unitree_robots/go2/scene_fixed.xml --leg all

--params runs the model fitted to the real robot by fit_model.py instead of
Unitree's joint parameters.
"""
import argparse
import json
import os
import time
from types import SimpleNamespace as NS

import mujoco
import numpy as np

from go2_log import JOINTS, LEGS, N, Logger
from joint_test import DT, HOME, build_trajectory, leg_joints

PHYSICS_DT = 0.0005  # 4 physics steps per command
JOINT_TYPES = ("hip", "thigh", "calf")


def load(scene, params=None):
    """The model and its 12 actuated joints in motor order.

    params, e.g. {"calf": {"damping": 0.5, "frictionloss": 0.4}}, replaces those
    joint parameters for every joint of that type ("delay_ms" is used by simulate).
    """
    m = mujoco.MjModel.from_xml_path(os.path.expanduser(scene))
    m.opt.timestep = PHYSICS_DT
    jid = m.actuator_trnid[:N, 0]  # actuators are in the robot's motor order (FR, FL, RR, RL); joints in the XML are not
    for i, j in enumerate(jid):
        for name, value in (params or {}).get(JOINTS[i].split("_")[1], {}).items():
            if name != "delay_ms":
                getattr(m, "dof_" + name)[m.jnt_dofadr[j]] = value
    return m, jid


def simulate(m, jid, targets, kp, kd, delay_ms=(0.0,) * N):
    """Lockstep run from the home pose; returns the state at every control step."""
    d = mujoco.MjData(m)
    qadr, vadr = m.jnt_qposadr[jid], m.jnt_dofadr[jid]
    d.qpos[qadr] = HOME
    mujoco.mj_forward(m, d)
    lag = np.round(np.asarray(delay_ms) / 1000 / DT).astype(int)  # a command reaches its motor this many steps late
    cols = np.arange(N)
    n = len(targets)
    rec = {k: np.empty((n, w)) for k, w in (("q", N), ("dq", N), ("tau", N), ("quat", 4), ("gyro", 3), ("acc", 3))}
    rec["time"] = np.empty(n)
    for k in range(n):
        q_cmd = targets[np.maximum(k - lag, 0), cols]
        rec["time"][k] = d.time
        rec["q"][k], rec["dq"][k], rec["tau"][k] = d.qpos[qadr], d.qvel[vadr], d.actuator_force[:N]
        rec["quat"][k], rec["gyro"][k], rec["acc"][k] = (d.sensor(s).data for s in ("imu_quat", "imu_gyro", "imu_acc"))
        for _ in range(round(DT / PHYSICS_DT)):
            d.ctrl[:N] = kp * (q_cmd - d.qpos[qadr]) - kd * d.qvel[vadr]  # clipped to ctrlrange by MuJoCo
            mujoco.mj_step(m, d)
    return rec


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("scene", help="scene from make_fixed_scene.py, e.g. .../go2/scene_fixed.xml")
    p.add_argument("--leg", default="all", choices=list(LEGS) + ["all"])
    p.add_argument("--kp", type=float, default=40.0)
    p.add_argument("--kd", type=float, default=1.0)
    p.add_argument("--params", help="JSON from fit_model.py: fitted delay and joint parameters per joint type")
    p.add_argument("--out", help="CSV path (default logs/simpure_<leg>_<time>.csv)")
    args = p.parse_args()

    params = json.load(open(args.params)) if args.params else {}
    m, jid = load(args.scene, params)
    labels, targets = build_trajectory(leg_joints(args.leg), HOME)
    delay = [params.get(j.split("_")[1], {}).get("delay_ms", 0.0) for j in JOINTS]
    rec = simulate(m, jid, targets, args.kp, args.kd, delay)

    out = args.out or os.path.join("logs", f"simpure_{args.leg}_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    log = Logger(out)
    cmd = NS(motor_cmd=[NS(q=0.0, kp=args.kp, kd=args.kd) for _ in range(N)])
    for k, label in enumerate(labels):
        for i in range(N):
            cmd.motor_cmd[i].q = targets[k, i]
        state = NS(
            tick=int(round(rec["time"][k] * 1000)),
            motor_state=[NS(q=rec["q"][k, i], dq=rec["dq"][k, i], tau_est=rec["tau"][k, i]) for i in range(N)],
            imu_state=NS(quaternion=rec["quat"][k], gyroscope=rec["gyro"][k], accelerometer=rec["acc"][k]),
            foot_force=[0.0] * 4,
        )
        log.write(label, state, cmd, t=rec["time"][k])
    log.close()
    print(f"Log saved to {out}")


if __name__ == "__main__":
    main()
