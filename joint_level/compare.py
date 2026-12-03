"""Compare joint_test.py logs from the simulator and the real Go2.

  python3 compare.py logs/sim_FR_x.csv logs/real_FR_y.csv --out report_FR
  python3 compare.py logs/sim_FR_x.csv --out report_FR_sim      (sim only)

Writes metrics.md and metrics.csv (one row per joint and test, sim / real /
real - sim) and one overlay plot per joint: commanded, simulated and real angle.
"""
import argparse
import os

import numpy as np
import pandas as pd


def segments(labels):
    """Consecutive runs of the same label: list of (label, first_row, last_row_exclusive)."""
    labels = list(labels)
    out, start = [], 0
    for i in range(1, len(labels) + 1):
        if i == len(labels) or labels[i] != labels[start]:
            out.append((labels[start], start, i))
            start = i
    return out


def fit_sine(t, y, f):
    """Least-squares fit y = A*sin(2*pi*f*t + phi) + c; returns (A, phi)."""
    w = 2 * np.pi * f * t
    (a, b, _), *_ = np.linalg.lstsq(np.column_stack([np.sin(w), np.cos(w), np.ones_like(t)]), y, rcond=None)
    return np.hypot(a, b), np.arctan2(b, a)


def sine_metrics(t, cmd, q, f):
    """Amplitude ratio and delay (ms) of q relative to cmd, from the second half of the segment."""
    half = t >= t[0] + (t[-1] - t[0]) / 2
    a_cmd, p_cmd = fit_sine(t[half], cmd[half], f)
    a_q, p_q = fit_sine(t[half], q[half], f)
    lag = (p_cmd - p_q + np.pi) % (2 * np.pi) - np.pi  # wrapped to [-pi, pi)
    return a_q / a_cmd, 1000 * lag / (2 * np.pi * f)


def step_metrics(t, q, q0, target):
    """Rise time 10-90 % (ms) and overshoot (%) of the step the joint actually made, and the
    final error (rad) against the command. The final value is the mean of the last 0.3 s."""
    t = t - t[0]
    q_final = np.mean(q[t >= t[-1] - 0.3])
    progress = (q - q0) / (q_final - q0)
    i10, i90 = np.argmax(progress >= 0.1), np.argmax(progress >= 0.9)
    rise = 1000 * (t[i90] - t[i10])
    overshoot = 100 * max(0.0, progress.max() - 1)
    return rise, overshoot, q_final - target


def test_metrics(df, label):
    """Metrics for one test segment ('FR_thigh/sine_1Hz', 'FR_thigh/step+', ...)."""
    joint, kind = label.split("/")
    rows = [s for s in segments(df["test"]) if s[0] == label]
    if not rows:
        return None
    _, a, b = rows[0]
    seg, before = df.iloc[a:b], df.iloc[max(a - 50, 0):a]
    t, cmd, q = seg["t"].to_numpy(), seg[f"q_cmd_{joint}"].to_numpy(), seg[f"q_{joint}"].to_numpy()
    tau, dq = seg[f"tau_{joint}"].to_numpy(), seg[f"dq_{joint}"].to_numpy()
    m = {
        "tracking RMS (rad)": np.sqrt(np.mean((q - cmd) ** 2)),
        "torque RMS (N*m)": np.sqrt(np.mean(tau ** 2)),
        "mean |power| (W)": np.mean(np.abs(tau * dq)),
    }
    if kind.startswith("sine_"):
        ratio, delay = sine_metrics(t, cmd, q, float(kind[5:-2]))
        m["amplitude ratio"], m["delay (ms)"] = ratio, delay
    else:
        q0 = before[f"q_{joint}"].mean() if len(before) else q[0]
        m["rise time (ms)"], m["overshoot (%)"], m["final error (rad)"] = step_metrics(t, q, q0, cmd[-1])
    return m


def sim_real_rms(sim, real, label):
    """RMS difference between simulated and real angle over the same segment, aligned at its start."""
    joint = label.split("/")[0]
    out = []
    for df in (sim, real):
        _, a, b = next(s for s in segments(df["test"]) if s[0] == label)
        seg = df.iloc[a:b]
        out.append((seg["t"].to_numpy() - seg["t"].iloc[0], seg[f"q_{joint}"].to_numpy()))
    (ts, qs), (tr, qr) = out
    n = ts <= min(ts[-1], tr[-1])
    return np.sqrt(np.mean((qs[n] - np.interp(ts[n], tr, qr)) ** 2))


def test_labels(df):
    seen = []
    for label, _, _ in segments(df["test"]):
        if "/" in label and not label.endswith("/rest") and label not in seen:
            seen.append(label)
    return seen


def plot_joint(joint, labels, runs, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(len(labels), 1, figsize=(10, 2.2 * len(labels)), squeeze=False)
    for ax, label in zip(axes[:, 0], labels):
        for name, df in runs.items():
            match = [s for s in segments(df["test"]) if s[0] == label]
            if not match:
                continue
            _, a, b = match[0]
            seg = df.iloc[a:b]
            t = seg["t"] - seg["t"].iloc[0]
            if name == next(iter(runs)):
                ax.plot(t, seg[f"q_cmd_{joint}"], "k--", lw=1, label="command")
            ax.plot(t, seg[f"q_{joint}"], lw=1.2, label=name)
        ax.set_title(label, fontsize=9, loc="left")
        ax.set_ylabel("angle (rad)")
    axes[-1, 0].set_xlabel("time since start of test (s)")
    axes[0, 0].legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("sim", help="CSV from joint_test.py --sim")
    p.add_argument("real", nargs="?", help="CSV from joint_test.py on the real robot (optional)")
    p.add_argument("--out", default="report", help="output folder (default report)")
    args = p.parse_args()

    runs = {"sim": pd.read_csv(args.sim)}
    if args.real:
        runs["real"] = pd.read_csv(args.real)
    os.makedirs(args.out, exist_ok=True)

    rows = []
    labels = test_labels(runs["sim"])
    for label in labels:
        per_run = {name: test_metrics(df, label) for name, df in runs.items()}
        for metric in per_run["sim"]:
            row = {"test": label, "metric": metric, "sim": per_run["sim"][metric]}
            if per_run.get("real"):
                row["real"] = per_run["real"][metric]
                row["real - sim"] = row["real"] - row["sim"]
            rows.append(row)
        if args.real and per_run.get("real"):
            rows.append({"test": label, "metric": "sim vs real angle RMS (rad)",
                         "real - sim": sim_real_rms(runs["sim"], runs["real"], label)})
    table = pd.DataFrame(rows)
    table.to_csv(os.path.join(args.out, "metrics.csv"), index=False)
    with open(os.path.join(args.out, "metrics.md"), "w") as f:
        cols = list(table.columns)
        f.write("| " + " | ".join(cols) + " |\n|" + "---|" * len(cols) + "\n")
        for _, r in table.iterrows():
            cells = [f"{v:.3f}" if isinstance(v, float) and not np.isnan(v) else ("" if isinstance(v, float) else str(v))
                     for v in r]
            f.write("| " + " | ".join(cells) + " |\n")

    for joint in dict.fromkeys(label.split("/")[0] for label in labels):
        plot_joint(joint, [l for l in labels if l.startswith(joint + "/")], runs,
                   os.path.join(args.out, f"{joint}.png"))
    print(f"Wrote {len(table)} metric rows and plots to {args.out}/")


if __name__ == "__main__":
    main()
