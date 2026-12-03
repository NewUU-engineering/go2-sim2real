"""Fit the simulator's joint parameters to a real joint-test log (system identification, as in PACE).

For each joint type (hip, thigh, calf) it searches the command delay, joint damping,
rotor inertia (armature) and friction that make the simulated joint angles match the
real ones on that joint's own tests. It changes one parameter at a time and keeps the
best value per joint type (coordinate search), then writes the result as JSON for
sim_joint_test.py --params. Values are effective: they describe how the joint behaves,
not a datasheet.

  python fit_model.py ~/go2-sim2real/unitree_mujoco/unitree_robots/go2/scene_hung.xml \\
      logs/real_FR_<time>.csv --out fitted_params.json
"""
import argparse
import json
from multiprocessing import Pool

import numpy as np
import pandas as pd

from go2_log import JOINTS, N
from joint_test import HOME, build_trajectory, leg_joints
from sim_joint_test import JOINT_TYPES, load, simulate

GRID = {  # delay in steps of the 2 ms command period
    "delay_ms": [0, 2, 4, 6, 8, 10, 12, 14, 16, 20],
    "damping": [0, 0.02, 0.05, 0.1, 0.2, 0.3, 0.4, 0.7, 1.0, 1.5],
    "armature": [0, 0.0025, 0.005, 0.01, 0.02, 0.04, 0.08],
    "frictionloss": [0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.8, 1.2],
}
START = {"delay_ms": 0, "damping": 0.1, "armature": 0.01, "frictionloss": 0.2}  # the values in Unitree's go2.xml


def gaps(scene, leg, params, real_q, kp, kd):
    """Sim-vs-real angle RMS (rad) per joint type, over that joint's own test segments."""
    m, jid = load(scene, params)
    labels, targets = build_trajectory(leg_joints(leg), HOME)
    q = simulate(m, jid, targets, kp, kd, [params[j.split("_")[1]]["delay_ms"] for j in JOINTS])["q"]
    labels = np.array(labels)
    out = {}
    for t in JOINT_TYPES:
        rows = np.char.startswith(labels, f"{leg}_{t}/")
        col = JOINTS.index(f"{leg}_{t}")
        out[t] = float(np.sqrt(np.mean((q[rows, col] - real_q[rows, col]) ** 2)))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("scene", help="scene_hung.xml for robot-day logs (the robot hung from the G1 frame)")
    p.add_argument("real", help="real-robot log from joint_test.py")
    p.add_argument("--kp", type=float, default=40.0)
    p.add_argument("--kd", type=float, default=1.0)
    p.add_argument("--rounds", type=int, default=2)
    p.add_argument("--out", default="fitted_params.json")
    args = p.parse_args()

    real = pd.read_csv(args.real)
    leg = real.test[real.test.str.contains("/")].iloc[0][:2]
    labels, _ = build_trajectory(leg_joints(leg), HOME)
    assert list(real.test) == labels, "the real log does not follow the standard test trajectory"
    real_q = real[[f"q_{j}" for j in JOINTS]].to_numpy()
    job = (args.scene, leg)

    best = {t: dict(START) for t in JOINT_TYPES}
    with Pool() as pool:
        before = gaps(*job, best, real_q, args.kp, args.kd)
        print("gap with Unitree's parameters (rad):", {t: round(v, 4) for t, v in before.items()})
        for r in range(args.rounds):
            for name, values in GRID.items():
                tries = [{t: {**best[t], name: v} for t in JOINT_TYPES} for v in values]
                res = pool.starmap(gaps, [(*job, prm, real_q, args.kp, args.kd) for prm in tries])
                for t in JOINT_TYPES:
                    best[t][name] = values[int(np.argmin([g[t] for g in res]))]
                print(f"round {r + 1}, {name}: {({t: best[t][name] for t in JOINT_TYPES})}", flush=True)
        after = gaps(*job, best, real_q, args.kp, args.kd)
    print("gap with the fitted parameters (rad):", {t: round(v, 4) for t, v in after.items()})
    json.dump({**best, "fitted_on": args.real, "scene": args.scene, "gap_before_rad": before, "gap_after_rad": after},
              open(args.out, "w"), indent=2)
    print(f"Saved {args.out}")


if __name__ == "__main__":
    main()
