#!/usr/bin/env python3
"""
analyze_run.py - turn one run folder into a metrics table and plots.

A run folder (made by save_run.sh) can contain:
  rl_sar.csv  rl_sar's own log (needs the CSV-logger patch): joints, targets, torques,
              timestamp_ms and the commands cmd_x / cmd_y / cmd_yaw. 50 rows/s.
              Exists for ALL three setups: rl_sar sim, unitree_mujoco, real robot.
  dds.csv     log_dds.py's log: joints, IMU, foot forces, base velocity. 200 rows/s.
              Exists for unitree_mujoco and the real robot (not for rl_sar's own sim).

Usage:
  python analyze_run.py runs/2026-11-26_um_L1
Output, inside the run folder:
  metrics.md, metrics.json, segments.md,
  plots/velocity_tracking.png, plots/joint_tracking_FR.png,
  plots/torque_power.png, plots/attitude.png, plots/foot_contacts.png (real robot only)
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")  # save files only, no window needed
import matplotlib.pyplot as plt

N = 12
# Unitree order (rt/lowstate, dds.csv q_0..q_11): FR, FL, RR, RL (hip, thigh, calf each)
UNITREE_LEGS = ["FR", "FL", "RR", "RL"]
# rl_sar.csv is in the POLICY's order. For HIMLoco, policy/go2/himloco/config.yaml has
# joint_mapping: [3,4,5,0,1,2,9,10,11,6,7,8] -> rl_sar index i = Unitree motor RLSAR_TO_UNITREE[i]
# so rl_sar's legs are FL, FR, RL, RR.
RLSAR_TO_UNITREE = [3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8]
RLSAR_LEGS = [UNITREE_LEGS[RLSAR_TO_UNITREE[3 * k] // 3] for k in range(4)]      # FL, FR, RL, RR
FR_IN_RLSAR = [RLSAR_TO_UNITREE.index(m) for m in (0, 1, 2)]                      # rl_sar columns of FR hip/thigh/calf
JOINT_NAMES_FR = ["FR_hip", "FR_thigh", "FR_calf"]
SETTLE_S = 1.0          # ignore the first second after every command change
FALL_ANGLE = 0.8        # rad (~46 deg) roll or pitch = fall
FALL_HEIGHT = 0.15      # m base height (only when base position is known = simulator)


# ---------------------------------------------------------------- loading
def load_rlsar(path):
    df = pd.read_csv(path, index_col=False)
    df = df.loc[:, ~df.columns.str.startswith("Unnamed")]   # rl_sar writes a trailing comma
    need = {"timestamp_ms", "cmd_x", "cmd_yaw"}
    if not need.issubset(df.columns):
        sys.exit(f"{path} has no timestamp/command columns. rl_sar was built WITHOUT the "
                 f"CSV-logger patch (guide step 3). Rebuild and run again.")
    df["t_mono"] = df["timestamp_ms"] / 1000.0
    return df


def retime_with_tick(df):
    """Use the robot's own clock (tick, ms) instead of the time the logger received each message.

    The Python logger can fall behind when the computer is busy and then writes messages
    seconds late (seen in run B: up to ~2.3 s). The tick inside each message is stamped by
    the robot/simulator when the message is made. We map tick onto the shared monotonic clock
    using the messages that arrived fastest (smallest delay), so the result lines up with
    rl_sar's timestamps.
    """
    if "tick" not in df or df["tick"].nunique() < 10:
        return df, "t_mono (receive time; no usable tick)"
    tick_s = df["tick"].astype("float64") / 1000.0
    wall = df["t_mono"].iloc[-1] - df["t_mono"].iloc[0]
    tspan = tick_s.iloc[-1] - tick_s.iloc[0]
    if wall <= 0 or not (0.95 < tspan / wall < 1.05):
        return df, "t_mono (receive time; tick rate does not match wall clock)"
    delay = df["t_mono"] - tick_s
    offset = delay.min()                      # the fastest-delivered message ~ zero delay
    df["receive_delay_s"] = delay - offset
    df["t_mono"] = tick_s + offset
    return df, f"tick (robot clock); logger delay median {df['receive_delay_s'].median():.3f} s, max {df['receive_delay_s'].max():.2f} s"


def align_to_rlsar(D, R):
    """Shift the logger's clock so its thigh angles line up with rl_sar's (accurate C++ timing).

    Both logs contain the same joint angles. After the tick re-timing a constant shift can remain
    (the logger may never fully catch up while the computer is busy), so we search for the shift
    that makes the four thigh angles agree best. Applied only if the match is clearly good.
    """
    tr = R["t_mono"].to_numpy()
    d = D.sort_values("t_mono").drop_duplicates("t_mono")
    td = d["t_mono"].to_numpy()
    pairs = [(i, RLSAR_TO_UNITREE[i]) for i in (1, 4, 7, 10)]          # thighs
    def err(lag):
        e = [np.mean((np.interp(tr + lag, td, d[f"q_{u}"].to_numpy()) - R[f"joint_pos_{i}"].to_numpy()) ** 2) for i, u in pairs]
        return float(np.sqrt(np.mean(e)))
    lags = np.arange(-8.0, 8.0001, 0.02)
    errs = [err(l) for l in lags]
    k = int(np.argmin(errs))
    fine = np.arange(lags[k] - 0.03, lags[k] + 0.0301, 0.002)
    ferrs = [err(l) for l in fine]
    j = int(np.argmin(ferrs))
    best_lag, best_err, err0 = float(fine[j]), float(ferrs[j]), err(0.0)
    if best_err < 0.05 and best_err < 0.7 * err0:
        D["t_mono"] = D["t_mono"] - best_lag
        return D, f"; aligned to rl_sar joints: shifted {-best_lag:+.2f} s (match error {best_err:.3f} rad)"
    return D, f"; NOT aligned to rl_sar joints (best match error {best_err:.3f} rad, at zero shift {err0:.3f}) - check timing"


def load_dds(path):
    df = pd.read_csv(path)
    df, df.attrs["time_base"] = retime_with_tick(df)
    q = df[["quat_w", "quat_x", "quat_y", "quat_z"]].to_numpy()
    w, x, y, z = q.T
    df["roll"] = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    df["pitch"] = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    df["yaw"] = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    # world-frame velocity -> robot heading frame (forward = vx_body)
    c, s = np.cos(df["yaw"]), np.sin(df["yaw"])
    df["vx_body"] = c * df["base_vx_world"] + s * df["base_vy_world"]
    df["vy_body"] = -s * df["base_vx_world"] + c * df["base_vy_world"]
    df["yaw_rate"] = df["gyro_z"]
    return df


# ---------------------------------------------------------------- helpers
def segments(t, cmd_x, cmd_yaw):
    """Split the run wherever the command changes. Returns list of (t_start, t_end, vx, yaw)."""
    segs, start = [], 0
    for i in range(1, len(t) + 1):
        if i == len(t) or cmd_x[i] != cmd_x[start] or cmd_yaw[i] != cmd_yaw[start]:
            segs.append((t[start], t[i - 1], float(cmd_x[start]), float(cmd_yaw[start])))
            start = i
    return segs


def settled_mask(t, segs):
    m = np.zeros(len(t), dtype=bool)
    for a, b, _, _ in segs:
        m |= (t >= a + SETTLE_S) & (t <= b)
    return m


def label(vx, yaw):
    if abs(vx) < 1e-6 and abs(yaw) < 1e-6:
        return "stop"
    if abs(yaw) < 1e-6:
        return "forward" if vx > 0 else "backward"
    if abs(vx) < 1e-6:
        return "turn left" if yaw > 0 else "turn right"
    return "arc"


def rmse(a):
    a = np.asarray(a, dtype=float)
    a = a[~np.isnan(a)]
    return float(np.sqrt(np.mean(a ** 2))) if len(a) else float("nan")


def step_frequency(t, thigh, segs):
    """Stride frequency (Hz) from zero crossings of the thigh angle in moving segments."""
    freqs = []
    for a, b, vx, yaw in segs:
        if label(vx, yaw) == "stop" or b - (a + SETTLE_S) < 1.5:
            continue
        m = (t >= a + SETTLE_S) & (t <= b)
        for leg in range(thigh.shape[1]):
            x = thigh[m, leg] - np.mean(thigh[m, leg])
            if np.std(x) < 0.02:          # leg barely moves
                continue
            crossings = np.sum(np.diff(np.signbit(x)) != 0)
            dur = t[m][-1] - t[m][0]
            if dur > 0:
                freqs.append(crossings / 2.0 / dur)
    return float(np.median(freqs)) if freqs else float("nan")


# ---------------------------------------------------------------- main analysis
def analyze(run_dir, make_plots=True):
    rp, dp = os.path.join(run_dir, "rl_sar.csv"), os.path.join(run_dir, "dds.csv")
    if not os.path.exists(rp):
        sys.exit(f"No rl_sar.csv in {run_dir}. Run save_run.sh after the run (guide step 6).")
    R = load_rlsar(rp)
    D = load_dds(dp) if os.path.exists(dp) else None
    dds_time_base = D.attrs.get("time_base", "t_mono") if D is not None else None
    if D is not None:
        D, note = align_to_rlsar(D, R)
        dds_time_base += note

    t0 = R["t_mono"].iloc[0]                       # t = 0 when the policy started (key '1')
    R["t"] = R["t_mono"] - t0
    t = R["t"].to_numpy()
    segs = segments(t, R["cmd_x"].to_numpy(), R["cmd_yaw"].to_numpy())
    ok_r = settled_mask(t, segs)
    moving_r = ok_r & ((R["cmd_x"].abs() > 0) | (R["cmd_yaw"].abs() > 0)).to_numpy()

    q = R[[f"joint_pos_{i}" for i in range(N)]].to_numpy()
    qt = R[[f"joint_pos_target_{i}" for i in range(N)]].to_numpy()
    dq = R[[f"joint_vel_{i}" for i in range(N)]].to_numpy()
    tau_cal = R[[f"tau_cal_{i}" for i in range(N)]].to_numpy()
    tau_est = R[[f"tau_est_{i}" for i in range(N)]].to_numpy()
    tau = tau_est if np.abs(tau_est).max() > 1e-6 else tau_cal   # rl_sar's own sim leaves tau_est = 0
    power = np.sum(np.abs(tau * dq), axis=1)

    M = {"run": os.path.basename(os.path.normpath(run_dir)),
         "duration_s": round(float(t[-1]), 1),
         "has_dds_log": D is not None,
         "torque_source": "tau_est (measured)" if tau is tau_est else "tau_cal (computed PD torque)"}
    M["joint_tracking_rmse_rad"] = rmse((q - qt)[ok_r].ravel())
    M["joint_tracking_rmse_moving_rad"] = rmse((q - qt)[moving_r].ravel())
    M["torque_rms_Nm"] = rmse(tau[moving_r].ravel())
    M["torque_peak_Nm"] = float(np.abs(tau).max())
    M["mech_power_moving_W"] = float(np.mean(power[moving_r])) if moving_r.any() else float("nan")
    M["stride_freq_Hz"] = step_frequency(t, q[:, [1, 4, 7, 10]], segs)

    seg_rows = []
    if D is not None:
        D = D[D["t_mono"] >= t0].copy()
        D["t"] = D["t_mono"] - t0
        D = pd.merge_asof(D.sort_values("t_mono"), R[["t_mono", "cmd_x", "cmd_yaw"]].sort_values("t_mono"),
                          on="t_mono", direction="backward")
        D = D[D["t"] <= t[-1] + 0.05]
        td = D["t"].to_numpy()
        ok_d = settled_mask(td, segs)
        has_vel = D["vx_body"].notna().any()
        M["dds_time_base"] = dds_time_base
        if "receive_delay_s" in D:
            M["logger_delay_max_s"] = float(D["receive_delay_s"].max())
        M["has_base_velocity"] = bool(has_vel)
        if has_vel:
            M["vx_tracking_rmse_mps"] = rmse((D["vx_body"] - D["cmd_x"])[ok_d])
        M["yaw_rate_tracking_rmse_radps"] = rmse((D["yaw_rate"] - D["cmd_yaw"])[ok_d])
        fell = (D["roll"].abs() > FALL_ANGLE) | (D["pitch"].abs() > FALL_ANGLE)
        if D["base_pz"].notna().any():
            fell |= D["base_pz"] < FALL_HEIGHT
        M["falls"] = int(np.sum(np.diff(fell.astype(int).to_numpy()) == 1) + int(fell.iloc[0]))
        M["max_abs_roll_deg"] = float(np.degrees(D["roll"].abs().max()))
        M["max_abs_pitch_deg"] = float(np.degrees(D["pitch"].abs().max()))
        ff = D[[f"foot_force_{i}" for i in range(4)]].to_numpy(dtype=float)
        if np.abs(ff).max() > 0:
            thr = 0.25 * np.percentile(ff, 95, axis=0)
            contact = ff > thr
            M["duty_factor"] = float(contact[ok_d & (D["cmd_x"].abs() > 0).to_numpy()].mean())
            D[[f"contact_{i}" for i in range(4)]] = contact
        else:
            M["duty_factor"] = "n/a (no foot-force data: simulator)"
        for a, b, vx, yaw in segs:
            m = (td >= a + SETTLE_S) & (td <= b)
            if not m.any():
                continue
            seg_rows.append({"t": f"{a:.1f}-{b:.1f}", "segment": label(vx, yaw), "cmd_vx": vx,
                             "meas_vx": float(D["vx_body"][m].mean()) if has_vel else float("nan"),
                             "cmd_yaw": yaw, "meas_yaw": float(D["yaw_rate"][m].mean())})

    # ------------------------------------------------ save tables
    with open(os.path.join(run_dir, "metrics.json"), "w") as f:
        json.dump(M, f, indent=2, default=str)
    with open(os.path.join(run_dir, "metrics.md"), "w") as f:
        f.write(f"# Metrics: {M['run']}\n\n| Metric | Value |\n|---|---|\n")
        for k, v in M.items():
            f.write(f"| {k} | {v:.3f} |\n" if isinstance(v, float) else f"| {k} | {v} |\n")
    if seg_rows:
        pd.DataFrame(seg_rows).round(3).to_markdown(os.path.join(run_dir, "segments.md"), index=False)

    if make_plots:
        plot(run_dir, R, D, segs, tau, power)
    return M, R, D


# ---------------------------------------------------------------- plots
def shade(ax, segs, names=False):
    """Grey background on moving segments; with names=True also write the segment name on top."""
    for a, b, vx, yaw in segs:
        name = label(vx, yaw)
        if name != "stop":
            ax.axvspan(a, b, color="0.92", zorder=0)
        if names and b - a > 1.0:
            ax.text((a + b) / 2, 1.01, name, transform=ax.get_xaxis_transform(),
                    ha="center", va="bottom", fontsize=8, color="0.25" if name != "stop" else "0.6")


def plot(run_dir, R, D, segs, tau, power):
    out = os.path.join(run_dir, "plots")
    os.makedirs(out, exist_ok=True)
    t = R["t"].to_numpy()
    name = os.path.basename(os.path.normpath(run_dir))

    # 1. velocity tracking: the "speed / velocity diagram"
    fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    ax[0].step(t, R["cmd_x"], where="post", color="k", lw=1.5, label="command")
    ax[1].step(t, R["cmd_yaw"], where="post", color="k", lw=1.5, label="command")
    if D is not None:
        if D["vx_body"].notna().any():
            ax[0].plot(D["t"], D["vx_body"], color="#1f77b4", lw=1, label="measured")
        else:
            ax[0].text(0.5, 0.5, "no base velocity in this log (real robot: use LiDAR odometry or tape)",
                       transform=ax[0].transAxes, ha="center", color="0.4")
        ax[1].plot(D["t"], D["yaw_rate"], color="#d62728", lw=1, label="measured (IMU gyro z)")
    else:
        for a in ax:
            a.text(0.5, 0.5, "no dds.csv: velocity not measured in rl_sar's own sim",
                   transform=a.transAxes, ha="center", color="0.4")
    ax[0].set_ylabel("forward speed vx (m/s)")
    ax[1].set_ylabel("yaw rate (rad/s)")
    ax[1].set_xlabel("time since policy start (s)   [grey = moving segments]")
    for i, a in enumerate(ax):
        shade(a, segs, names=(i == 0))
        a.grid(alpha=0.3)
        a.legend(loc="upper right", fontsize=8)
    ax[0].set_title(f"Velocity tracking: {name}", pad=16)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "velocity_tracking.png"), dpi=130)
    plt.close(fig)

    # 2. joint tracking, front-right leg
    fig, ax = plt.subplots(3, 1, figsize=(10, 7), sharex=True)
    for k in range(3):
        c = FR_IN_RLSAR[k]
        ax[k].plot(t, R[f"joint_pos_target_{c}"], "k--", lw=1, label="target (policy)")
        ax[k].plot(t, R[f"joint_pos_{c}"], color="#2ca02c", lw=1, label="actual")
        ax[k].set_ylabel(f"{JOINT_NAMES_FR[k]} (rad)")
        shade(ax[k], segs)
        ax[k].grid(alpha=0.3)
    ax[0].legend(loc="upper right", fontsize=8)
    ax[-1].set_xlabel("time (s)")
    ax[0].set_title(f"Joint tracking, front-right leg: {name}")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "joint_tracking_FR.png"), dpi=130)
    plt.close(fig)

    # 3. torque and power
    fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    for leg in range(4):
        ax[0].plot(t, tau[:, 3 * leg + 2], lw=0.8, label=f"{RLSAR_LEGS[leg]} calf")
    ax[0].set_ylabel("calf torque (Nm)")
    ax[0].legend(fontsize=8, ncol=4)
    ax[1].plot(t, power, color="#9467bd", lw=0.8)
    ax[1].set_ylabel("mech. power sum|tau*dq| (W)")
    ax[1].set_xlabel("time (s)")
    for a in ax:
        shade(a, segs)
        a.grid(alpha=0.3)
    ax[0].set_title(f"Torque and power: {name}")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "torque_power.png"), dpi=130)
    plt.close(fig)

    if D is not None:
        # 4. attitude
        fig, ax = plt.subplots(figsize=(10, 3.5))
        ax.plot(D["t"], np.degrees(D["roll"]), lw=0.8, label="roll")
        ax.plot(D["t"], np.degrees(D["pitch"]), lw=0.8, label="pitch")
        ax.axhline(math.degrees(FALL_ANGLE), color="r", ls=":", lw=1)
        ax.axhline(-math.degrees(FALL_ANGLE), color="r", ls=":", lw=1, label="fall threshold")
        shade(ax, segs)
        ax.set_ylabel("deg")
        ax.set_xlabel("time (s)")
        ax.legend(fontsize=8)
        ax.grid(alpha=0.3)
        ax.set_title(f"Body attitude: {name}")
        fig.tight_layout()
        fig.savefig(os.path.join(out, "attitude.png"), dpi=130)
        plt.close(fig)
        # 5. foot contacts (real robot only)
        if "contact_0" in D:
            fig, ax = plt.subplots(figsize=(10, 2.5))
            for i in range(4):
                c = D[f"contact_{i}"].to_numpy()
                ax.fill_between(D["t"], i - 0.4, i + 0.4, where=c, step="post", color="k")
            ax.set_yticks(range(4))
            ax.set_yticklabels(UNITREE_LEGS)
            ax.set_xlabel("time (s)")
            ax.set_title(f"Foot contacts (black = on the ground): {name}")
            fig.tight_layout()
            fig.savefig(os.path.join(out, "foot_contacts.png"), dpi=130)
            plt.close(fig)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir", help="run folder, e.g. runs/2026-11-26_um_L1")
    a = ap.parse_args()
    M, _, _ = analyze(a.run_dir)
    print(open(os.path.join(a.run_dir, "metrics.md")).read())
    seg = os.path.join(a.run_dir, "segments.md")
    if os.path.exists(seg):
        print("Per segment (settled part only):\n" + open(seg).read())
    print(f"Plots saved in {os.path.join(a.run_dir, 'plots')}/")
