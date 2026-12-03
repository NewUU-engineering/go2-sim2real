# go2-sim2real: measuring the sim-to-real gap of the Go2 walking policy

NewUU robotics internship, task "Go2: research and measure the sim2real gap of the deployed walking policy".
**Part A, joint level:** Samandar Karimov. **Part B, behaviour level:** Marvarid Parmonova.
**Status (2 Dec 2026):** real-robot tests done on 30 Nov 2026 and analysed for both parts. Part A (joint level): [joint_level/report_joint_level.md](joint_level/report_joint_level.md). Part B (behaviour level): [docs/research/go2-sim2real/05-sim-results-and-gap-report.md](docs/research/go2-sim2real/05-sim-results-and-gap-report.md) § 3.

We take the walking policy the deployment team runs on our Unitree Go2 (rl_sar's HIMLoco policy, kp 40 / kd 1) and measure how differently the robot behaves in simulation and in reality, at two levels:

| Part | Robot | Test | Measures |
|---|---|---|---|
| A, joint level | strapped on a narrow support, legs in the air | steps and sines on every joint, one at a time | how the motors follow commands: delay, overshoot, amplitude, friction |
| B, behaviour level | walking on a flat floor | a 38 s command script: forward, backward, turns, arc, stops | how the whole robot walks: speed tracking, turning, gait, torque, power, falls |

## Repository layout

```
go2-sim2real/                    clone to exactly ~/go2-sim2real
├── README.md                    this page
├── setup/check_env.sh           read-only check: is this laptop ready? (run it first)
├── joint_level/                 Part A: joint_test.py, sim_joint_test.py, compare.py, protocol.md, report, literature
├── behaviour_level/             Part B: log_dds.py, analyze_run.py, compare_runs.py, save_run.sh,
│                                autopilot.py (sim only), L1_operator_sheet.md, patches/ (3 rl_sar patches)
├── docs/research/go2-sim2real/  Part B docs: literature review, protocol, reproduction guide,
│                                troubleshooting, results report (also for the NewUU-engineering docs repo)
└── results/
    ├── real/joint_level/        Part A real-robot logs (gzip), fitted joint parameters, report tables and figures
    ├── real/behaviour_level/    Part B: the two full L1 runs (trimmed), metrics + plots, 2 m trial times
    └── sim/                     committed simulation baselines
        ├── joint_level/         Part A: sim_all.csv.gz, metrics + 12 overlay plots (pure MuJoCo, kp 40 / kd 1)
        └── behaviour_level/     Part B: runs/ (7 runs + 1 kept as pitfall evidence) and comparisons/
```

Added inside the workspace during setup, **not committed** (see `.gitignore`): `rl_sar/`, `unitree_mujoco/`, `unitree_sdk2/`, `unitree_sdk2_python/`, `cyclonedds/`, `.venv/`, and the live output folders `runs/`, `comparisons/`, `joint_level/logs/`.

## Setup on a new laptop (Ubuntu 22.04 or 24.04)

1. `git clone https://github.com/NewUU-engineering/go2-sim2real ~/go2-sim2real`
2. Follow [the reproduction guide](docs/research/go2-sim2real/03-reproduction-guide.md), steps 2–5: system packages, rl_sar at `376d42c` + the 3 patches from `behaviour_level/patches/`, unitree_mujoco (C++), Python venv. Skip the WSL steps on native Ubuntu.
3. Part A's fixed scene: `python3 joint_level/make_fixed_scene.py ~/go2-sim2real/unitree_mujoco/unitree_robots/go2`
4. `./setup/check_env.sh` until it says `0 to fix` (with the robot cable: `./setup/check_env.sh <interface>`).
5. Rehearse in simulation before any real-robot session:
   - Part A: `cd joint_level && python3 sim_joint_test.py ~/go2-sim2real/unitree_mujoco/unitree_robots/go2/scene_fixed.xml --leg FR`, then once over DDS with the C++ simulator (`joint_level/README.md`, "Rehearsing the real-robot script").
   - Part B: run B of the reproduction guide (unitree_mujoco + `log_dds.py` + `rl_real_go2 lo`).

## Order on robot day

1. **Listen-only check:** robot standing in its normal mode, `behaviour_level/log_dds.py` on the robot's interface. It sends nothing and proves the network works.
2. **Part A:** robot on the support. `cd joint_level && python3 joint_test.py --iface <interface> --leg FR` (FR twice, then FL, RR, RL). Stop: Ctrl+C (legs go soft). Procedure: `joint_level/protocol.md`.
3. **Lay the robot on the floor.** No restart: Part A leaves Unitree's controller off, which is what `rl_real_go2` needs. If Part B starts on a fresh power-on instead, lie the robot down first: `rl_real_go2` switches the controller off without lying it down.
4. **Part B:** robot on the floor. T2 `log_dds.py --iface <interface>`, T3 `rl_real_go2 <interface>`, human operator with `behaviour_level/L1_operator_sheet.md`, 3 runs. Stop ladder: `Space` (stop walking) → `9` (lie down) → `P` (go soft) → battery off; from the remote, `B` (lie down) or `L1`+`X` (soft).
5. **Analyse the same day** with each part's own scripts; copy all logs to two places.
6. **Power the robot off** at the end; on the next power-on it walks with Unitree's controller again.

Step by step, with commands: [06-real-robot-day.md](docs/research/go2-sim2real/06-real-robot-day.md).

**Never run `joint_test.py` and `rl_real_go2` at the same time:** both send motor commands. **Never run either during another team's session** (e.g. SLAM): only one program may control the legs.

## Key settings (identical in simulation and on the robot)

| Setting | Value |
|---|---|
| Policy | rl_sar HIMLoco `himloco.pt`, md5 `80875bb1713e4d6bcd179da5d1842251`, rl_sar commit `376d42c` |
| Gains | kp 40, kd 1 (both parts) |
| Joint order in DDS logs | Unitree: FR, FL, RR, RL (rl_sar's own `rl_sar.csv` uses the policy order FL, FR, RL, RR; `analyze_run.py` maps it) |
| DDS domain | 0 on the real robot; Part A's simulator mode uses 1 on `lo` |
| Laptop address | `192.168.123.99/24` on the wired connection; robot `192.168.123.161` |
| Command limits (Part B) | ±0.3 m/s, ±0.5 rad/s (patch `command_limits`) |

## Log formats

Each part keeps its own format; the joint order is the same, so renaming columns is enough to read the other part's files.
- **Part A** (`joint_level/go2_log.py`, 500 Hz): `t, tick, test, q_cmd_*, kp_*, kd_*, q_*, dq_*, tau_*, quat_*, gyro_*, acc_*, foot_*`, with joint names (`q_FR_hip` …).
- **Part B** (`behaviour_level/log_dds.py`, 200 Hz, + rl_sar's `rl_sar.csv` at 50 Hz): `t_mono, tick, q_0..11, dq_0..11, tau_est_0..11, quat_*, gyro_*, acc_*, foot_force_0..3, base_*` (base velocity only in simulation). Details: reproduction guide § 11.
