# Go2 sim2real gap: joint-level tests (Part A)

Scripts for measuring the joint-level sim2real gap of the Unitree Go2: how each leg joint follows the same commands in simulation and on the real robot, with the body held still and the legs in the air. The test procedure and safety rules are in [protocol.md](protocol.md), the results in [report_joint_level.md](report_joint_level.md).

| File | What it does |
|---|---|
| `joint_test.py` | Runs the joint tests on the real robot: steps of ±0.2 rad and sines of 0.15 rad at 0.5, 1, 2 and 4 Hz, one joint at a time, at 500 Hz, kp 40 / kd 1 |
| `sim_joint_test.py` | The simulator baseline: the same tests in pure MuJoCo, physics in lockstep with the commands (no software delay). `--params` runs the fitted model |
| `go2_log.py` | The log format (columns below) |
| `compare.py` | Metrics table and overlay plots from a simulator log and a real-robot log |
| `make_fixed_scene.py` | Makes copies of Unitree's Go2 model with the body fixed in the air (`scene_fixed.xml`) or hanging from a hook on its back handle, as on robot day (`scene_hung.xml`) |
| `fit_model.py` | Fits delay, damping, rotor inertia and friction per joint type to a real log (system identification) |
| `real_report.py` | The report's tables and figures from the real logs: body fixed vs hanging vs fitted model |
| `test_compare.py` | Self-check of the metrics, the simulator's joint order and the fitted-model options: `python -m pytest test_compare.py` |

## Setup

Part A uses the shared workspace: follow the [repository README](../README.md), "Setup on a new laptop". Part A needs only the Python tools (`.venv` with `unitree_sdk2py`, `mujoco`, `numpy`, `pandas`, `matplotlib`) and the fixed and hanging models:

```bash
cd ~/go2-sim2real && source .venv/bin/activate
python joint_level/make_fixed_scene.py ~/go2-sim2real/unitree_mujoco/unitree_robots/go2
pip install pytest   # only for the self-check
```

All commands below run in `~/go2-sim2real/joint_level` with `(.venv)` active.

## In the simulator

**Baseline** (about 30 s, the same result on every computer):
```bash
python sim_joint_test.py ~/go2-sim2real/unitree_mujoco/unitree_robots/go2/scene_fixed.xml --leg all
python compare.py logs/simpure_all_<time>.csv --out report_sim
```
The baseline used in the report is already in `../results/sim/joint_level/`.

**Rehearsing the real-robot script** over the same network path as the real robot (do this once on the laptop that will drive the robot). Terminal 1, Unitree's C++ simulator with the fixed body on DDS domain 1:
```bash
sudo ip link set lo multicast on
cd ~/go2-sim2real/unitree_mujoco/simulate/build
./unitree_mujoco -r go2 -s scene_fixed.xml -i 1 -n lo
```
Terminal 2: `python joint_test.py --sim --leg FR`, then Enter. The legs move to the home pose and run the tests for 73 s. Don't use these numbers as the baseline: the simulator runs against the wall clock, which adds delay.

## On the real robot

Follow [protocol.md](protocol.md): it covers the support, the people and the order of steps. The laptop's wired connection needs the fixed address `192.168.123.99`, netmask `255.255.255.0`. Find the interface name with `ip a` (for example `enp3s0`), then:

```bash
python joint_test.py --iface enp3s0 --leg FR
python compare.py ../results/sim/joint_level/sim_all.csv.gz logs/real_FR_<time>.csv --out report_FR
```

## Results of the real-robot tests (30 Nov 2026)

The real logs are in `../results/real/joint_level/logs/` (gzip CSV, readable by every script here) and the analysis in [report_joint_level.md](report_joint_level.md). To redo the fit and the report's tables and figures, see the report's "How to reproduce".

## Log format

One row per control step:

| Columns | Meaning | Unit |
|---|---|---|
| `t` | time since the log started | s |
| `tick` | the robot's own clock (simulated time in `sim_joint_test.py`) | ms |
| `test` | test segment, e.g. `FR_thigh/sine_2Hz`, `FR_calf/step+`, `ramp` | |
| `q_cmd_*`, `kp_*`, `kd_*` | command sent: target angle, stiffness, damping, per joint | rad, N·m/rad, N·m·s/rad |
| `q_*`, `dq_*`, `tau_*` | measured angle, velocity and estimated torque, per joint | rad, rad/s, N·m |
| `quat_*`, `gyro_*`, `acc_*` | IMU orientation, angular velocity, acceleration | –, rad/s, m/s² |
| `foot_*` | foot force sensors (raw value) | |

Joint names follow the robot's motor order, the same order as Part B's `dds.csv`: `FR_hip, FR_thigh, FR_calf, FL_…, RR_…, RL_…` = `q_0 … q_11`.

## Known differences in the simulator

These belong in the gap analysis, not in the robot:
- The simulator reports **no foot forces**, and with the body fixed the **accelerometer reads 0**. Neither matters for the joint tests.
- `sim_joint_test.py` holds each target for 2 ms, like the robot, and applies the PD law every 0.5 ms physics step (the real motor driver runs its PD loop faster still). It has no communication delay, so any delay the real robot adds shows up in full.
- The model's joints have damping 0.1, armature 0.01 and friction loss 0.2 (`go2.xml`). These are the parameters to fit when reducing the gap (see the literature review, PACE).
