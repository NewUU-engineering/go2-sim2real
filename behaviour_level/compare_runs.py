#!/usr/bin/env python3
"""
compare_runs.py - put several runs side by side (e.g. rl_sar sim vs unitree_mujoco vs real).

Usage:
  python compare_runs.py runs/2026-11-26_rlsim_L1 runs/2026-11-26_um_L1 --out comparisons/sim_vs_sim
Output:
  <out>/comparison.md                 metrics table, one column per run
  <out>/velocity_overlay.png          measured speed and yaw rate of all runs on one plot
  <out>/joint_overlay_FR_thigh.png    front-right thigh angle of all runs on one plot
"""
import argparse
import os

import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from analyze_run import analyze, FR_IN_RLSAR, segments, shade

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("runs", nargs="+", help="two or more run folders")
ap.add_argument("--out", required=True, help="folder for the comparison, e.g. comparisons/sim_vs_sim")
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)

results = [analyze(r, make_plots=True) for r in a.runs]
names = [m["run"] for m, _, _ in results]

table = pd.DataFrame({m["run"]: m for m, _, _ in results})
table = table.drop(index=["run"])
table = table.apply(lambda col: col.map(lambda v: round(v, 3) if isinstance(v, float) else v))
with open(os.path.join(a.out, "comparison.md"), "w") as f:
    f.write("# Run comparison\n\n")
    f.write(table.to_markdown())
    f.write("\n\nSame command timetable in every run is required for a fair comparison.\n")

fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
_, R0, _ = results[0]
ax[0].step(R0["t"], R0["cmd_x"], where="post", color="k", lw=1.5, label="command")
ax[1].step(R0["t"], R0["cmd_yaw"], where="post", color="k", lw=1.5, label="command")
for (m, R, D), n in zip(results, names):
    if D is not None:
        if D["vx_body"].notna().any():
            ax[0].plot(D["t"], D["vx_body"], lw=1, label=n)
        ax[1].plot(D["t"], D["yaw_rate"], lw=1, label=n)
segs0 = segments(R0["t"].to_numpy(), R0["cmd_x"].to_numpy(), R0["cmd_yaw"].to_numpy())
ax[0].set_ylabel("forward speed vx (m/s)")
ax[1].set_ylabel("yaw rate (rad/s)")
ax[1].set_xlabel("time since policy start (s)   [grey = moving segments]")
for i, x in enumerate(ax):
    shade(x, segs0, names=(i == 0))
    x.grid(alpha=0.3)
    x.legend(fontsize=8, loc="lower left")
ax[0].set_title("Velocity tracking, all runs (runs without a velocity log are not shown)", pad=16)
fig.tight_layout()
fig.savefig(os.path.join(a.out, "velocity_overlay.png"), dpi=130)
plt.close(fig)

fig, ax = plt.subplots(figsize=(10, 3.5))
for (m, R, D), n in zip(results, names):
    ax.plot(R["t"], R[f"joint_pos_{FR_IN_RLSAR[1]}"], lw=0.8, label=n)
ax.set_ylabel("FR thigh (rad)")
ax.set_xlabel("time (s)")
ax.grid(alpha=0.3)
ax.legend(fontsize=8)
fig.tight_layout()
fig.savefig(os.path.join(a.out, "joint_overlay_FR_thigh.png"), dpi=130)
plt.close(fig)

print(open(os.path.join(a.out, "comparison.md")).read())
print(f"Plots saved in {a.out}/")
