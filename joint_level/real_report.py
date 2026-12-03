"""Tables and figures for the joint-level report from the real-robot logs.

For every real log it simulates the same leg with three models and compares them:
  fixed   Unitree's joint parameters, body fixed (the simulation baseline);
  hung    Unitree's joint parameters, body hanging like on robot day;
  fitted  the parameters from fit_model.py, body hanging.

  python real_report.py ~/go2-sim2real/unitree_mujoco/unitree_robots/go2 ../results/real/joint_level/logs/real_*.csv.gz \\
      --params ../results/real/joint_level/fitted_params.json --out ../results/real/joint_level

Writes metrics_long.csv (every test, model and metric), summary.md (the report's tables)
and three figures: frequency_response.png, gap_by_model.png, overlay_FR.png.
"""
import argparse
import json
import os

import numpy as np
import pandas as pd

from compare import segments, sim_real_rms, test_labels, test_metrics
from go2_log import JOINTS
from joint_test import DT, HOME, build_trajectory, leg_joints
from sim_joint_test import JOINT_TYPES, load, simulate

COLORS = {"command": "#191919", "fixed": "#257de0", "real": "#f47230", "fitted": "#00b894", "hung": "#f2a600"}
NAMES = {"fixed": "simulation, body fixed", "hung": "simulation, body hanging", "fitted": "fitted model, body hanging",
         "real": "real robot"}
FREQS = ["0.5", "1", "2", "4"]


def sim_log(scene, leg, params, kp, kd):
    """Simulated run of one leg in the columns compare.py reads."""
    m, jid = load(scene, params)
    labels, targets = build_trajectory(leg_joints(leg), HOME)
    rec = simulate(m, jid, targets, kp, kd, [params.get(j.split("_")[1], {}).get("delay_ms", 0) for j in JOINTS])
    cols = {"t": np.arange(len(labels)) * DT, "test": labels}
    for i, j in enumerate(JOINTS):
        cols[f"q_cmd_{j}"], cols[f"q_{j}"] = targets[:, i], rec["q"][:, i]
        cols[f"dq_{j}"], cols[f"tau_{j}"] = rec["dq"][:, i], rec["tau"][:, i]
    return pd.DataFrame(cols)


def leg_mean(df, keys):
    """Mean over legs, where repeated runs of a leg are averaged first."""
    return df.groupby(keys + ["leg"])["value"].mean().groupby(keys).mean()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("model_dir", help="folder with scene_fixed.xml and scene_hung.xml (make_fixed_scene.py)")
    p.add_argument("real", nargs="+", help="real-robot logs from joint_test.py (.csv or .csv.gz)")
    p.add_argument("--params", required=True, help="fitted_params.json from fit_model.py")
    p.add_argument("--kp", type=float, default=40.0)
    p.add_argument("--kd", type=float, default=1.0)
    p.add_argument("--out", default="report_real")
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)
    folder = os.path.expanduser(args.model_dir)
    fitted = json.load(open(args.params))
    models = {"fixed": ("scene_fixed.xml", {}), "hung": ("scene_hung.xml", {}), "fitted": ("scene_hung.xml", fitted)}

    rows, sims, reals = [], {}, {}
    for path in args.real:
        real = pd.read_csv(path)
        leg = real.test[real.test.str.contains("/")].iloc[0][:2]
        run = os.path.basename(path).split(".")[0]
        reals[run] = real
        for name, (scene, params) in models.items():
            if (name, leg) not in sims:
                sims[name, leg] = sim_log(os.path.join(folder, scene), leg, params, args.kp, args.kd)
        for label in test_labels(real):
            joint_type, kind = label.split("/")[0][3:], label.split("/")[1]
            base = {"leg": leg, "run": run, "joint": joint_type, "test": kind}
            rows += [{**base, "model": "real", "metric": k, "value": v} for k, v in test_metrics(real, label).items()]
            for name in models:
                sim = sims[name, leg]
                rows += [{**base, "model": name, "metric": k, "value": v} for k, v in test_metrics(sim, label).items()]
                rows.append({**base, "model": name, "metric": "gap (rad)", "value": sim_real_rms(sim, real, label)})
    T = pd.DataFrame(rows)
    T.to_csv(os.path.join(args.out, "metrics_long.csv"), index=False)

    # gap per joint type: mean over a joint's tests, then over legs
    gap = leg_mean(T[T.metric == "gap (rad)"], ["joint", "model"]).unstack("model").reindex(JOINT_TYPES)
    per_test = leg_mean(T[T.metric != "gap (rad)"], ["joint", "test", "metric", "model"])

    def val(j, test, metric, model):
        return per_test.get((j, test, metric, model), np.nan)

    lines = ["## Sines: amplitude ratio / delay (ms), average over the four legs", "",
             "| Joint | Model | " + " | ".join(f"{f} Hz" for f in FREQS) + " |", "|---|---|" + "---|" * len(FREQS)]
    for j in JOINT_TYPES:
        for mdl in ["fixed", "real", "fitted"]:
            cells = [f"{val(j, f'sine_{f}Hz', 'amplitude ratio', mdl):.2f} / {val(j, f'sine_{f}Hz', 'delay (ms)', mdl):.0f}" for f in FREQS]
            lines.append(f"| {j} | {NAMES[mdl]} | " + " | ".join(cells) + " |")
    lines += ["", "## Steps (average of +0.2 and -0.2 rad)", "",
              "| Joint | Model | Rise time 10-90 % (ms) | Overshoot (%) | Final error (rad) | Torque RMS (N*m) |", "|---|---|---|---|---|---|"]
    for j in JOINT_TYPES:
        for mdl in ["fixed", "real", "fitted"]:
            c = [np.mean([val(j, s, met, mdl) for s in ("step+", "step-")]) for met in
                 ("rise time (ms)", "overshoot (%)", "final error (rad)", "torque RMS (N*m)")]
            lines.append(f"| {j} | {NAMES[mdl]} | {c[0]:.0f} | {c[1]:.1f} | {c[2]:+.3f} | {c[3]:.2f} |")
    lines += ["", "## Sim vs real angle RMS (rad): mean over a joint's tests, average over the four legs", "",
              "| Joint | Body fixed | Body hanging | Fitted model | Explained by the hanging | Explained by the fit | Left |",
              "|---|---|---|---|---|---|---|"]
    for j in JOINT_TYPES:
        f0, h, fi = gap.loc[j, "fixed"], gap.loc[j, "hung"], gap.loc[j, "fitted"]
        share = [round(100 * x / f0) + 0 for x in (f0 - h, h - fi, fi)]  # + 0 turns -0 into 0
        lines.append(f"| {j} | {f0:.4f} | {h:.4f} | {fi:.4f} | {share[0]} % | {share[1]} % | {share[2]} % |")
    per_run = T[(T.metric == "gap (rad)") & (T.model == "fitted")].groupby(["run", "joint"])["value"].mean().unstack("joint")
    lines += ["", "## Fitted model: gap per run (rad); the fit used only the first FR run", "",
              "| Run | " + " | ".join(JOINT_TYPES) + " |", "|---|" + "---|" * len(JOINT_TYPES)]
    lines += [f"| {r} | " + " | ".join(f"{per_run.loc[r, j]:.4f}" for j in JOINT_TYPES) + " |" for r in per_run.index]
    open(os.path.join(args.out, "summary.md"), "w").write("\n".join(lines) + "\n")

    figures(per_test, gap, sims, reals, args.out)
    print(f"Wrote metrics_long.csv, summary.md and figures to {args.out}/")


def figures(per_test, gap, sims, reals, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.grid": True, "grid.color": "#e5e5e5", "grid.linewidth": 0.6, "axes.edgecolor": "#999999"})

    # 1. frequency response: amplitude ratio and delay per joint type
    fig, ax = plt.subplots(2, 3, figsize=(10, 5.4), sharex=True, sharey="row")
    x = np.arange(len(FREQS))
    for c, j in enumerate(JOINT_TYPES):
        for r, metric in enumerate(["amplitude ratio", "delay (ms)"]):
            a = ax[r, c]
            for mdl in ["fixed", "real", "fitted"]:
                y = [per_test.get((j, f"sine_{f}Hz", metric, mdl), np.nan) for f in FREQS]
                a.plot(x, y, "-o", color=COLORS[mdl], lw=2, ms=5, label=NAMES[mdl])
            a.set_title(f"{j}: {metric}", loc="left", fontsize=9)
            a.set_xticks(x, [f"{f} Hz" for f in FREQS])
    handles, names = ax[0, 0].get_legend_handles_labels()
    fig.legend(handles, names, loc="upper center", ncol=3, fontsize=8, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(os.path.join(out, "frequency_response.png"), dpi=150)
    plt.close(fig)

    # 2. gap by model
    fig, a = plt.subplots(figsize=(7, 3.4))
    w = 0.26
    for k, mdl in enumerate(["fixed", "hung", "fitted"]):
        vals = gap[mdl].to_numpy()
        bars = a.bar(np.arange(3) + (k - 1) * w, vals, w - 0.02, color=COLORS[mdl], label=NAMES[mdl])
        a.bar_label(bars, [f"{v:.4f}" for v in vals], fontsize=7, padding=2, color="#191919")
    a.set_xticks(np.arange(3), JOINT_TYPES)
    a.grid(axis="x", visible=False)
    a.set_ylabel("sim vs real angle RMS (rad)")
    a.legend(fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "gap_by_model.png"), dpi=150)
    plt.close(fig)

    # 3. time series, front-right leg (first FR run)
    run = next((r for r in reals if "_FR_" in r), None)
    if run is None:
        return
    tests = [("FR_hip/step+", 0.4), ("FR_hip/sine_4Hz", 2.0), ("FR_calf/step+", 0.4), ("FR_calf/sine_0.5Hz", 6.0)]
    fig, ax = plt.subplots(2, 2, figsize=(10, 5.4))
    for a, (label, span) in zip(ax.flat, tests):
        joint = label.split("/")[0]
        for name, df in [("real", reals[run]), ("fixed", sims["fixed", "FR"]), ("fitted", sims["fitted", "FR"])]:
            _, i0, i1 = next(s for s in segments(df["test"]) if s[0] == label)
            seg = df.iloc[i0:i1]
            t = seg["t"].to_numpy() - seg["t"].iloc[0]
            keep = t <= span
            if name == "real":
                a.plot(t[keep], seg[f"q_cmd_{joint}"].to_numpy()[keep], "--", color=COLORS["command"], lw=1.2, label="command")
            a.plot(t[keep], seg[f"q_{joint}"].to_numpy()[keep], color=COLORS[name], lw=2, label=NAMES[name])
        a.set_title(label, loc="left", fontsize=9)
        a.set_xlabel("time since start of test (s)")
        a.set_ylabel("angle (rad)")
    ax[0, 0].legend(fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "overlay_FR.png"), dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
