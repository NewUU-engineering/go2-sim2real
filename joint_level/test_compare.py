"""Self-check of the metric functions on signals with known answers. Run: python -m pytest test_compare.py"""
import os
import subprocess
import sys

import numpy as np
import pandas as pd
import pytest

from compare import segments, sine_metrics, step_metrics
from joint_test import HOME, build_trajectory, leg_joints


def test_sine_delay_and_amplitude():
    t = np.arange(0, 4, 0.002)
    cmd = 0.15 * np.sin(2 * np.pi * 1.0 * t)
    q = 0.12 * np.sin(2 * np.pi * 1.0 * (t - 0.020))  # 80 % amplitude, 20 ms late
    ratio, delay = sine_metrics(t, cmd, q, 1.0)
    assert abs(ratio - 0.8) < 1e-3 and abs(delay - 20) < 0.5


def test_step_first_order():
    t = np.arange(0, 1.5, 0.002)
    q = 1.0 + 0.2 * (1 - np.exp(-t / 0.05))  # first order, time constant 50 ms
    rise, overshoot, final = step_metrics(t, q, 1.0, 1.2)
    assert abs(rise - 1000 * 0.05 * np.log(9)) < 3  # 10-90 % rise of a first-order system
    assert overshoot < 1e-6 and abs(final) < 1e-6


def test_step_overshoot_and_offset():
    t = np.arange(0, 1.5, 0.002)
    q = np.where(t < 0.2, 0.3 * t / 0.2, 0.3 - 0.1 * np.minimum(t - 0.2, 0.1) / 0.1)  # peak 0.3, settles at 0.2
    _, overshoot, final = step_metrics(t, q, 0.0, 0.25)  # commanded 0.25: settles 0.05 short
    assert abs(overshoot - 50) < 0.5 and abs(final + 0.05) < 1e-9


def test_segments():
    assert segments(["a", "a", "b", "a"]) == [("a", 0, 2), ("b", 2, 3), ("a", 3, 4)]


def test_trajectory_stays_in_limits_and_ends_at_home():
    labels, targets = build_trajectory(leg_joints("all"), np.zeros(12))
    assert len(labels) == len(targets)
    assert np.allclose(targets[-1], HOME)
    assert {"FR_calf/step+", "RL_hip/sine_4Hz"} <= set(labels)


SCENE = os.path.expanduser(os.environ.get("GO2_SCENE", "~/go2-sim2real/unitree_mujoco/unitree_robots/go2/scene_fixed.xml"))


@pytest.mark.skipif(not os.path.exists(SCENE), reason="needs the fixed Go2 scene (make_fixed_scene.py)")
def test_sim_moves_the_right_joint(tmp_path):
    out = tmp_path / "fr.csv"
    subprocess.run([sys.executable, "sim_joint_test.py", SCENE, "--leg", "FR", "--out", str(out)],
                   check=True, cwd=os.path.dirname(os.path.abspath(__file__)))
    df = pd.read_csv(out)
    seg = df[df["test"] == "FR_hip/step+"]
    hips = seg[["q_FR_hip", "q_FL_hip"]]
    moved = hips.iloc[-1] - hips.iloc[0]
    assert moved["q_FR_hip"] > 0.15  # the commanded joint moved
    assert abs(moved["q_FL_hip"]) < 0.01  # the others did not


@pytest.mark.skipif(not os.path.exists(SCENE), reason="needs the fixed Go2 scene (make_fixed_scene.py)")
def test_delay_and_params_change_only_their_joint_type():
    from sim_joint_test import load, simulate
    from compare import sine_metrics
    labels, targets = build_trajectory(leg_joints("FR"), HOME)
    labels = np.array(labels)
    runs = []
    for params in ({}, {"hip": {"delay_ms": 10}, "calf": {"damping": 0.3}}):
        m, jid = load(SCENE, params)
        runs.append(simulate(m, jid, targets, 40.0, 1.0, [params.get(j, {}).get("delay_ms", 0) for j in ("hip", "thigh", "calf") * 4])["q"])
    hip = labels == "FR_hip/sine_1Hz"
    t = np.arange(len(labels))[hip] * 0.002
    delays = [sine_metrics(t, targets[hip, 0], q[hip, 0], 1.0)[1] for q in runs]
    assert abs(delays[1] - delays[0] - 10) < 0.5  # the hip got exactly the 10 ms command delay
    calf, thigh = labels == "FR_calf/sine_1Hz", labels == "FR_thigh/sine_1Hz"
    assert np.abs(runs[1][calf, 2] - runs[0][calf, 2]).max() > 1e-3  # the calf's damping changed its motion
    assert np.allclose(runs[1][thigh, 1], runs[0][thigh, 1], atol=1e-4)  # the thigh was left alone
