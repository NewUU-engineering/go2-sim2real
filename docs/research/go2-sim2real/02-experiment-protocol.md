# 02 · Experiment protocol

This page says **what** we measure, **how**, and **why this way**, so that any run, in any simulator or on the real Go2, can be compared with any other. How to run each test step by step is in [03-reproduction-guide.md](03-reproduction-guide.md).

## 1. Question

How differently does the deployed walking policy behave in simulation and on the real Unitree Go2, and where do the differences come from?

- **Policy under test:** rl_sar HIMLoco Go2 policy (`himloco.pt`, md5 `80875bb1713e4d6bcd179da5d1842251`), the same file the deployment team runs on the robot.
- **Deployment program:** rl_sar commit `376d42c` + our three patches ([03 § 3.3](03-reproduction-guide.md#33-apply-the-three-patches-in-this-order)).
- **Controller settings (from the policy config, never changed):** policy at 50 Hz, joint PD with Kp = 40 N·m/rad and Kd = 1 N·m·s/rad, torque limit 33.5 N·m.

## 2. Two test levels

| Level | Owner | What it isolates | Test |
|---|---|---|---|
| **Joint level** (robot strapped on a narrow support, legs in the air) | Part A (Samandar Karimov) | the actuators alone: PD tracking, motor lag, friction, latency, without ground contact | step and sine targets on all 12 joints, one joint at a time ([§ 5](#5-joint-level-protocol-part-a)) |
| **Behaviour level** (robot walking on flat ground) | Part B (Marvarid Parmonova) | the whole loop: policy + actuators + sensing + contact | the L1 command script below |

Joint tests come first on the real robot: if a single motor already behaves differently from simulation, every walking difference partly inherits that.

## 3. Behaviour-level test: the L1 command script

**Design rules:**
- **Same script everywhere.** One fixed timetable for every simulator run and every real run.
- **Gentle commands** (≤ 0.3 m/s, ≤ 0.5 rad/s, "L1"). These are well inside the policy's range and safe for a first real-robot session, and the same limits are enforced in code (command cap patch).
- **One thing at a time.** Each segment changes one command: forward, backward, turn left, turn right. Only the last moving segment (arc) combines two.
- **Stops between segments**, so every moving segment starts from standing and the drift while stopped can be measured.
- **Fixed duration** of each segment (4 s moving, 3 s stop), long enough to reach steady walking after the 1 s settle window.

| t (s) | Segment | vx (m/s) | yaw rate (rad/s) | Keys |
|---|---|---|---|---|
| 0–3 | stop (policy on) | 0 | 0 | `1` |
| 3–7 | forward | 0.3 | 0 | `W W W` |
| 7–10 | stop | 0 | 0 | `Space` |
| 10–14 | backward | −0.3 | 0 | `S S S` |
| 14–17 | stop | 0 | 0 | `Space` |
| 17–21 | turn left on the spot | 0 | +0.5 | `Q` × 5 |
| 21–24 | stop | 0 | 0 | `Space` |
| 24–28 | turn right on the spot | 0 | −0.5 | `E` × 5 |
| 28–31 | stop | 0 | 0 | `Space` |
| 31–35 | arc | 0.2 | +0.3 | `W W Q Q Q` |
| 35–38 | stop | 0 | 0 | `Space` |

Lateral (sideways) commands are not part of L1, because the task asks for forward, turn and stop segments. An optional extension is proposed in [05 § 6](05-sim-results-and-gap-report.md#6-recommendations).

**Operator:** an autopilot in simulation (exact timing); a human with the operator sheet on the real robot. A manual simulation run stayed within 2–4 % of the autopilot runs, so human timing does not distort the metrics.

**Repetitions:** at least 3 runs per platform. The run-to-run spread is the **noise floor**; a sim-vs-real difference counts only if it is clearly larger.

## 4. What is recorded and how it is analysed

### 4.1 Signals

| Signal | Source in sim | Source on the real Go2 | Log |
|---|---|---|---|
| joint position, velocity, target | rl_sar logger | rl_sar logger | `rl_sar.csv` (50 Hz) |
| commands (vx, vy, yaw) | rl_sar logger | rl_sar logger | `rl_sar.csv` |
| joint torque | `tau_cal` (run A) / `tau_est` (run B) | `tau_est` from the motor drivers | both |
| IMU (orientation, gyro, accelerometer) | simulated IMU | real IMU | `dds.csv` (200 Hz) |
| foot forces | not published by the simulator | foot sensors | `dds.csv` |
| body position and velocity | simulator ground truth (`rt/sportmodestate`) | **not available** while rl_sar controls the robot | `dds.csv` |

Both logs use the same column names in simulation and on the real robot, so the same analysis script runs on both. The real robot's missing body velocity is replaced by: yaw rate from the gyro, and forward speed from floor marks + video (distance ÷ time per segment).

### 4.2 Metrics (computed by `analyze_run.py`)

| Metric | Definition | Unit |
|---|---|---|
| Velocity tracking RMSE (vx) | RMS of (measured body-frame forward speed − commanded), over all samples **except the first 1 s after each command change** (settle window) | m/s |
| Yaw-rate tracking RMSE | same, for yaw rate (IMU gyro z) | rad/s |
| Per-segment mean speed | mean measured vx and yaw rate in each segment, after the settle window (`segments.md`) | m/s, rad/s |
| Joint tracking RMSE | RMS of (joint position − policy target), all 12 joints, after the settle window | rad |
| Stride frequency | from zero crossings of the thigh angles in moving segments | Hz |
| Duty factor (contact timing) | fraction of time each foot is loaded (foot force above threshold), moving segments | – |
| Torque RMS / peak | over moving segments | N·m |
| Mechanical power | mean of Σ\|τ·q̇\| over the 12 joints, moving segments | W |
| Falls | roll or pitch beyond 0.8 rad (46°), or base height below 0.15 m (sim only) | count |
| Max roll / pitch | largest absolute body tilt | deg |

### 4.3 Time alignment

rl_sar's log and the DDS log come from different programs. The analysis (1) re-times DDS rows with the robot's own millisecond `tick`, then (2) aligns the DDS log to rl_sar's log by matching the four thigh angles, and reports the shift and the match error. A run is accepted for velocity metrics only if the match error is below about 0.02 rad. This step exists because of a logger artefact we found ([T-18](04-troubleshooting.md#t-18)).

### 4.4 Comparison rule

For each metric: **difference = real − sim** (or run B − run A for the sim-to-sim check), reported with the run-to-run spread of both sides. Interpretation:
- difference within the spread → no measurable gap;
- larger → a gap; its pattern across metrics is compared with simulation "fingerprints" (one parameter changed at a time) to suggest the cause ([05 § 5](05-sim-results-and-gap-report.md#5-where-a-gap-can-come-from)).

## 5. Joint-level protocol (Part A)

Full protocol, safety rules and procedure: `joint_level/protocol.md` (Samandar Karimov). Summary:
- **Setup:** the body rests on a narrow support under the belly (about 8 cm wide, at most 20 cm long, at least 40 cm tall), strapped, legs free. No hanger is needed. In simulation the body is fixed in the air (`make_fixed_scene.py`); the elastic band is not used, because it lets the body swing and a rigid support doesn't.
- **Signals:** on each of the 12 joints in turn, around the standing pose: steps of ±0.2 rad (1.5 s) and sines of 0.15 rad at 0.5, 1, 2 and 4 Hz, with 1 s rests. One leg takes 73 s.
- **Controller:** joint PD at the policy's gains, kp 40 / kd 1, targets at 500 Hz (`joint_test.py`).
- **Simulation baseline:** `sim_joint_test.py`, pure MuJoCo with the physics stepped in lockstep with the commands, so it has no software delay. Unitree's Python simulator added 10–20 ms and is not used for the baseline.
- **Logged:** command, angle, velocity, torque estimate for every joint at 500 Hz, plus IMU and foot forces (`joint_level/go2_log.py`, same joint order as `dds.csv`).
- **Metrics** (`compare.py`): tracking RMS, rise time and overshoot, final error, amplitude ratio and delay per sine frequency, torque and power, sim vs real angle RMS; one overlay plot per joint.
- **Analysis:** a delay larger at every frequency points to latency; differences mainly at 2–4 Hz point to damping and rotor inertia; flat sine tops and larger final errors point to friction.

## 6. Safety

Simulation runs are risk-free but are a rehearsal for the real session. On the real robot: the team's Go2 safety protocol and checklist apply, with an operator, a spotter and a supervising mentor; the command cap is active; the joint tests run first, with the robot strapped on its support; the step-by-step plan for the session is [06-real-robot-day.md](06-real-robot-day.md).
