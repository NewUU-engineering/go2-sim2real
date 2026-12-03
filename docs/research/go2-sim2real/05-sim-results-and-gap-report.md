# 05 · Results and sim2real gap report

> **Status (2 Dec 2026):** simulation and real-robot results final for both parts. Real-robot session on 30 Nov 2026: behaviour level in § 3 (2 full L1 runs + 8 trials over 2 m); joint level (Part A) in [07](07-joint-level-report.md), summary in § 3.0.
> **Authors:** Marvarid Parmonova (behaviour level, Part B). Part A (joint level): Samandar Karimov.
> **Data:** real runs `runs/2026-11-30_real_L1_s01…s10` (§ 3) plus 7 simulation runs (3 run A, 1 manual run A, 3 run B), plus 2 runs kept as evidence of pitfalls. Every number below is in `runs/<name>/metrics.json` and `comparisons/2026-11-28_runA_vs_runB/comparison.md`.

## Summary

We ran the deployed HIMLoco Go2 policy through a fixed 38-second command script (forward, backward, turn left, turn right, arc, with stops in between) in two MuJoCo setups that share an identical robot model:

- **run A:** rl_sar's own simulator;
- **run B:** Unitree's simulator driven over DDS by the unchanged real-robot program `rl_real_go2`.

1. **The two simulators agree within ~3 %** on joint tracking, power and stride frequency. The software path (in-process vs DDS, PD at 200 Hz vs 1 kHz) does not change the behaviour, so run B is a valid "sim" column for the comparison with the real robot.
2. **The policy walks at about ¾ of the commanded speed:** 76 % forward and 71 % backward, very repeatably.
3. **Turning on the spot essentially fails:**
   - left: 4 % of the command;
   - right: 15 %, and it varies between runs;
   - turning while walking (arc) reaches 78 % of the speed and 41 % of the turn rate.
4. **No falls in 7 runs.** One recovered stumble while walking backward (1 of 4 run-A runs), during which the rear-left calf motor hit its torque limit (33.5 N·m).
5. On the way we found and fixed **two deployment bugs** and **two measurement pitfalls**:
   - the bugs: no limit on keyboard commands, and the remote's sticks silently overriding the keyboard;
   - the pitfalls: a logger backlog that looked like a 3 s control delay, and a left/right leg-order mix-up.

   The pitfalls would have produced false sim2real findings. The bugs affect the real robot directly.

**Real robot (30 Nov 2026, § 3):**
- **Never fell.** Turning error is as in simulation.
- **Works harder than in simulation:** joint tracking error +29 %, torque +35 %, power +40 %, stride frequency +27 %.
- **Slower:** forward −7 % and backward **−15 %** vs the same-day simulation.
- **Curves** while walking straight (+0.045 rad/s forward, the opposite way backward).
- **Stands on one diagonal (FL + RR)**, which matches the motors that got hot.
- **Turning:** on-the-spot left turning fails as in simulation; right turning works a little better.
- **Red light:** a slowly flashing red light (hardware abnormality) appeared at the end of the 40-minute session. Its cause still needs to be checked.

---

## 1. Setup

| | Run A | Run B |
|---|---|---|
| Simulator | rl_sar `rl_sim_mujoco` (MuJoCo 3.2.7) | `unitree_mujoco` C++ (MuJoCo 3.3.6) |
| Controller program | rl_sim_mujoco (policy in the same process) | `rl_real_go2 lo`, the real-robot program |
| Communication | in-process | DDS `rt/lowcmd` / `rt/lowstate`, as on the robot |
| PD torque recomputed | 200 Hz | 1 kHz |
| Robot model | rl_sar_zoo Go2 MJCF | unitree_robots Go2 MJCF, **byte-identical** to A's |
| Floor | `scene_flat.xml` (default scene minus obstacles) | same file |
| Logs | `rl_sar.csv` | `rl_sar.csv` + `dds.csv` (body velocity, IMU, torques) |
| Runs | 3 autopilot + 1 manual | 3 autopilot |

Policy, config and code version are identical in all runs: `himloco.pt` md5 `80875bb…`, rl_sar `376d42c` + patches, command cap ±0.3 m/s, ±0.5 rad/s. Protocol details: [02-experiment-protocol.md](02-experiment-protocol.md).

## 2. Results

### 2.1 Run A vs run B (sim-to-sim check)

Mean ± standard deviation over runs. Run A: run1, run3, manual1 (run2 reported separately, § 2.4). Run B: run1–3.

| Metric | Run A | Run B | B − A |
|---|---|---|---|
| Joint tracking RMSE, all samples [rad] | 0.136 ± 0.002 | 0.138 ± 0.001 | +1 % |
| Joint tracking RMSE, moving [rad] | 0.135 ± 0.002 | 0.143 ± 0.002 | +6 % |
| Torque RMS, moving [N·m] | 5.28 ± 0.07 | 5.39 ± 0.03 | +2 % |
| Torque peak [N·m] | 21.8 ± 0.8 | 27.0 ± 2.0 | see note |
| Mechanical power, moving [W] | 13.6 ± 0.3 | 13.2 ± 0.5 | −3 % |
| Stride frequency [Hz] | 0.91 ± 0.07 | 0.90 ± 0.05 | 0 % |
| Falls | 0 (+1 recovered stumble in run2) | 0 | |

**Note on peak torque:** run A reports the PD torque computed by rl_sar (`tau_cal`, because rl_sim_mujoco leaves the measured torque empty), while run B reports the simulator's joint torque (`tau_est`), which is what the real motors will report. Short contact spikes appear in the second but not the first, so the peaks are not directly comparable. The RMS values, which are comparable, agree within 2 %.

**Interpretation:** every comparable metric agrees within the run-to-run spread or a few percent. The software path is not a source of gap. Run B (same program, same DDS layer and same logger as the real robot) is the reference simulation for the real comparison.

![Joint overlay](assets/joint_overlay_FR_thigh_runA_vs_runB.png)
*Front-right thigh angle in all six runs. Forward, backward and arc segments overlap closely across simulators. During the on-the-spot turns (17–21 s, 24–28 s) the thigh barely oscillates: the legs hardly step.*

### 2.2 Velocity tracking (run B)

| Metric | run1 | run2 | run3 | Mean ± SD |
|---|---|---|---|---|
| vx tracking RMSE [m/s] | 0.058 | 0.054 | 0.052 | 0.055 ± 0.003 |
| Yaw-rate tracking RMSE [rad/s] | 0.236 | 0.217 | 0.227 | 0.227 ± 0.009 |
| Max roll [deg] | 4.5 | 5.1 | 3.9 | 4.5 ± 0.6 |
| Max pitch [deg] | 5.1 | 8.5 | 5.5 | 6.4 ± 1.8 |

Per segment, mean measured value after the 1 s settle window:

| Segment | Command | run1 | run2 | run3 | **Mean ± SD** | % of command |
|---|---|---|---|---|---|---|
| forward | vx 0.30 m/s | 0.219 | 0.231 | 0.235 | **0.228 ± 0.008** | 76 % |
| backward | vx −0.30 m/s | −0.229 | −0.203 | −0.208 | **−0.213 ± 0.014** | 71 % |
| turn left (on the spot) | yaw 0.50 rad/s | 0.013 | 0.026 | 0.025 | **0.021 ± 0.007** | 4 % |
| turn right (on the spot) | yaw −0.50 rad/s | −0.047 | −0.125 | −0.057 | **−0.076 ± 0.042** | 15 % |
| arc: speed | vx 0.20 m/s | 0.156 | 0.155 | 0.157 | **0.156 ± 0.001** | 78 % |
| arc: turn | yaw 0.30 rad/s | 0.110 | 0.130 | 0.128 | **0.123 ± 0.011** | 41 % |
| stops | 0 | \|vx\| ≤ 0.009, \|yaw\| ≤ 0.016 | | | | no drift |

Run 1 was recorded with the first logger version and aligned with a larger match error (0.021 rad vs 0.006–0.007), so its numbers are slightly less certain. They agree with runs 2–3 anyway.

![Velocity overlay, run B](assets/velocity_overlay_runB.png)
*Commanded (black) vs measured forward speed and yaw rate, three run-B runs, segments labelled. Forward and backward under-track by about a quarter; on-the-spot turns stay near zero (left) or start and fade (right).*

### 2.3 Gait, torque and attitude

- **Gait:** a trot at about 0.9 strides per second per foot in both simulators. Duty factor (contact timing) needs foot forces, which the simulator does not publish; it will be measured on the real robot (foot sensors).
- **Torque and power:** about 5.3 N·m RMS and 13 W of mechanical power while moving, far below the 33.5 N·m limit except in the stumble below.
- **Attitude:** roll and pitch stay within 9°; the fall threshold is 46°.

![Torque and power, run B run3](assets/runB3_torque_power.png)

### 2.4 Outlier: the backward stumble (run A, run2)

At about 13–14 s, at the end of the backward segment:
- the **rear-left** calf torque jumped to 33.5 N·m, which is the policy's torque limit, so the motor saturated;
- the rear-right calf went to about −20 N·m;
- mechanical power showed a one-sample spike above 3 kW, which is a simulated hard contact or slip, not physical power.

The robot recovered without falling, and the rest of the run matched the others. Commands and timing were identical to run1 and run3, so walking backward at 0.3 m/s is close to the edge of what this policy handles robustly. The run is excluded from the averages and reported here. **For robot day:** the spotter should be ready during the backward segment.

![Stumble](assets/runA2_stumble_torque_power.png)

## 3. Real robot (30 Nov 2026)

**Session:**
- Lab floor (smooth vinyl tiles), Go2 EDU, laptop with native Ubuntu 22.04 (`enp55s0`), rl_sar `376d42c` + our 3 patches, policy md5 `80875bb…`.
- People: Samandar Karimov (operator), Marvarid Parmonova (stopwatch, observations), Asilbek Yallaboyev (supervising mentor).
- Part A (joint tests, robot hung from the G1 lifting frame) came first, about 30 min before Part B.
- All of Part B ran in **one long `rl_real_go2` session (about 40 min)**, later split into `runs/2026-11-30_real_L1_s01 … s10`:

| Runs | What was done |
|---|---|
| `s03`, `s04` | **the full L1 script** (two complete runs; in `s03` the arc got `Q`×4, yaw 0.4) |
| `s05`–`s10` | **2 m speed trials:** forward 0.3 m/s or backward −0.3 m/s held until the robot crossed the 2 m mark, timed with a stopwatch |
| `s01`, `s02` | first short checks (0.1–0.3 m/s) |

**Sim reference:** run B recorded the same day on the same laptop (`2026-11-30_um_L1_run1–3`), as decided in [06](06-real-robot-day.md).
**Analysis window:** the L1 runs were trimmed to the 38 s test (± 3 s) before analysis. The untrimmed logs include several minutes of standing, which dilute the tracking errors.

### 3.0 Joint level (Part A), in short

With the robot hung from the G1 lifting frame and its legs in the air (30 Nov 2026), details in [07](07-joint-level-report.md):
- the motors match the simulation within 0.005–0.015 rad;
- communication delay is about 2 ms;
- the knees lag 11–26 ms more than in simulation (most at slow motions) and need about 40 % more torque. A fitted model explains this as about 2.5× the friction plus a 10 ms knee-only lag;
- hips and thighs are better damped than the model.

### 3.1 Sim vs real (L1 script, 2 real runs vs 3 sim runs)

| Metric | Sim (run B, same laptop) | Real (s03, s04) | Real − Sim | Beyond the spread? |
|---|---|---|---|---|
| Joint tracking RMSE, moving [rad] | 0.136 ± 0.000 | 0.175 ± 0.003 | **+29 %** | yes |
| Torque RMS [N·m] | 5.21 ± 0.03 | 7.02 ± 0.14 | **+35 %** | yes |
| Torque peak [N·m] | 22.5 ± 0.2 | 26.7 ± 0.2 | +19 % | yes |
| Mechanical power, moving [W] | 11.8 ± 0.2 | 16.5 ± 0.2 | **+40 %** | yes |
| Stride frequency [Hz] | 0.85 ± 0.01 | 1.07 ± 0.06 | **+27 %** | yes |
| Yaw-rate tracking RMSE [rad/s] | 0.223 ± 0.012 | 0.215 ± 0.003 | −4 % | no |
| Max roll / pitch [deg] | 3.1 / 4.9 | 4.5 / 3.5 | +1.4 / −1.4 | small |
| Falls | 0 in 3 | **0 in 2 L1 runs + 6 trials** | – | – |
| Alignment match error [rad] | ≤ 0.002 | 0.001 | – | logs trustworthy |

**Per segment (yaw rate from the IMU gyro, rad/s, mean after the 1 s settle window):**

| Segment | Command | Sim (3 runs) | Real s03 | Real s04 | Comment |
|---|---|---|---|---|---|
| forward | 0 | −0.002 … −0.005 | **+0.047** | **+0.044** | real robot curves **left** while walking forward |
| backward | 0 | −0.009 … −0.014 | **−0.050** | **−0.060** | real robot curves the other way walking backward |
| turn left (on the spot) | +0.5 | −0.001 … +0.149 | 0.008 (2 %) | 0.005 (1 %) | fails in both: starts (~0.15) and fades to 0 |
| turn right (on the spot) | −0.5 | −0.016 … −0.044 | **−0.100 (20 %)** | **−0.124 (25 %)** | real turns right **better** than the same-day sim |
| arc | +0.3 | 0.116 … 0.121 (40 %) | 0.181 (yaw cmd 0.4) | **0.170 (57 %)** | real arc turns more |

### 3.2 Walking speed from the 2 m trials

The robot reports no body velocity under rl_sar (sport mode, which runs Unitree's estimator, is off). So the speed came from a stopwatch over a 2 m marked distance, from standstill. The sim value is the time the same-day run B needs for 2 m, extrapolated from its 4 s segment (start-up included).

| Direction | Sim, time for 2 m | Real, time for 2 m (4 trials) | Real mean | Average speed sim → real | Real − Sim |
|---|---|---|---|---|---|
| forward (+0.3 m/s) | 8.07 s | 8.66, 8.33, 8.15, 9.30 s | 8.61 s | 0.248 → **0.232 m/s** (83 % → 77 % of cmd) | **−7 %** |
| backward (−0.3 m/s) | 9.84 s | 11.37, 11.77, 11.40, 12.10 s | 11.66 s | 0.203 → **0.172 m/s** (68 % → 57 % of cmd) | **−15 %** |

**Cross-check:** the command durations logged by rl_sar in the trials (`s07`, `s09`, `s10`: forward 8.5–9.0 s, backward 11.6–12.5 s) agree with the stopwatch. The operator pressed `Space` when the robot crossed the 2 m mark.

![2 m times and leg load](assets/real_vs_sim_2m_and_leg_load.png)
*Left: time to cover 2 m, sim vs real; dots are individual trials. Right: calf torque of each leg while standing under the policy, real (three standing phases) vs simulation (start and end of a run); the labels show how warm each leg felt by hand after the session.*

![Real run s04](assets/real_s04_velocity_tracking.png)
*Real run s04: commanded vs measured yaw rate. Turning left starts (~0.15 rad/s) and fades; turning right holds about −0.12 rad/s. Forward and backward show the opposite yaw drifts.*

### 3.3 Observations during the session

1. **The robot walks in a lower, crouched posture.**
   - The calf angle while standing goes from about −1.8 rad before walking to about **−2.03 rad after walking**. rl_sar's get-up pose is about −1.6, and the policy's default pose is −1.5.
   - The same drift happens in simulation (−1.75 → −1.90 … −2.01), so it's a **property of the policy**. The real robot ends up 0.05–0.1 rad more bent.
2. **It doesn't walk straight:** about +0.045 rad/s while walking forward, i.e. ~20° over a 2 m trial, and −0.05 to −0.06 rad/s backward. In simulation the same segments are straight within 0.015 rad/s.
3. **Backward is clearly slower than forward,** −15 % vs −7 % relative to simulation.
4. **On-the-spot turning:** left still fails; right works partly, a bit better than in simulation. Turning while walking (arc) works and turns more than in simulation.
5. **Two diagonal legs carry the robot while it stands** (figure, right):
   - FL and RR calves hold 11–16 N·m; FR and RL hold 0.5–3 N·m.
   - The foot sensors agree: FL ≈ 46–48 and RR ≈ 52–56, vs FR ≈ 16–18 and RL ≈ 27–28 (raw units).
   - **By hand after the session, RR was the hottest, FL hot, RL normal and FR cool,** exactly the ranking of these torques.
   - The same diagonal (FL + RR) carried the load in every standing phase of the 40 min session.
   - The policy does this in simulation too, but there the loaded diagonal changes from run to run (FL + RR at the start of a run, FR + RL at the end).
   - With rl_sar's get-up pose (before `1`), the load was spread evenly (5.9–11.3 N·m on all calves).
6. **FL did not seem to help during the turns.** Part A independently found the **FL calf to be the slowest joint**: delay 57 ms vs 47–51 ms for the other calves and 35 ms in simulation, and the lowest amplitude ratio (0.94 vs 0.98–0.99), measured with the robot hung from the G1 frame before Part B.
7. **A slowly flashing red light at the end of the session.** Per the Go2 manual, this means a hardware abnormality.
   - When it appeared, the robot had been powered on for about 4.2 h by its own clock (3.5 h when Part B started), including Part A and about 40 min of Part B.
   - During those 40 min it was standing for most of the time (over 80 % of the logged time), with RR and FL continuously at 10–16 N·m.
   - Motor temperature and battery voltage were **not logged**, so the cause can't be confirmed from our data. Sustained load on two motors is a plausible explanation, to be checked.
8. **Foot contact timing (duty factor) isn't reliable yet.** Even with a foot in the air during walking, the lowest readings stay at 12–18 raw units (an offset), so the 25 %-of-peak threshold marks the feet as on the ground ~90 % of the time. The sensors need a zero offset or a calibrated threshold before contact timing can be compared.

### 3.4 Interpretation (where the gap comes from)

| Observation | Most likely source (§ 5) | Evidence | Status |
|---|---|---|---|
| Joint tracking +29 %, torque +35 %, power +40 %, stride +27 % | **actuators:** real joints follow targets more slowly | Part A: knees lag 11–26 ms more than in simulation and need ~40 % more torque; a fitted model explains this as ~2.5× the friction plus a ~10 ms knee-only lag; hips and thighs are better damped than the model | consistent with Part A's fitted model |
| Faster stepping (+27 %) with similar turning error | **contact / actuators:** the policy steps faster when the legs respond more slowly | fingerprint table: lower gains → stride frequency changes, more power | hypothesis |
| Curving while walking straight (opposite sign forward and backward) | **asymmetry on the robot:** uneven leg loading, one slower calf (FL) | the loaded diagonal and the slow FL calf found independently; not seen in sim | hypothesis; repeat with the robot rotated 180° on the floor to rule out the floor |
| Backward −15 % vs forward −7 % | **the policy's weak direction + actuators** | backward was also the least robust direction in simulation (the run-A stumble) | consistent |
| Turning left fails, right partly works | **policy** (fails in sim too); asymmetry makes right slightly easier on this robot | same pattern in all sim runs | confirmed policy property |
| Uneven standing load → heating → red light | **policy standing behaviour + hardware asymmetry** | load ranking = temperature ranking felt by hand | needs temperature logs |

### 3.5 Lessons for the next session

1. **Log motor temperatures and battery voltage.** They're already in `rt/lowstate` (motor temperature per joint, battery voltage/current). Add them to `log_dds.py`, so heating and the red light can be explained.
2. **Don't leave the robot standing under the policy between tests.** Press `9` (lie down) between runs; standing loads FL and RR continuously.
3. **Check the red-light cause** in the Unitree app or with the mentors before the next session, and let the motors cool down.
4. **Calibrate the foot sensors** (record the values with the robot lifted) to make the contact-timing metric usable.
5. **Repeat the 2 m trials with the robot facing the other way** on the same floor. If the curving keeps the same direction relative to the robot, it comes from the robot, not the floor.
6. **Rerun the full L1 script 3 times in a row** (we have 2 complete runs) for a proper spread on the real side.

## 4. Findings

1. **The simulator setup is not the gap.** Two different software paths into MuJoCo give the same behaviour. Any real-vs-sim difference we measure later comes from physics, actuators, sensing or timing on the robot, not from the choice of simulator.
2. **Speed under-tracking (~25 %) is a property of the policy, not of the robot.** It is already present in simulation. On the real robot, compare against the simulated 0.23 m/s, not against the commanded 0.3 m/s.
3. **On-the-spot turning is the policy's main weakness.**
   - The legs barely step when only a yaw command is given (joint overlay, 17–21 s).
   - It is not caused by a simulator parameter: in an earlier one-factor sweep (friction, sensor noise, latency up to 40 ms, gains ±30 %, payload up to 3 kg), no change restored turning.
   - It is also reported by the deployment team ("it turns, but slowly").
   - Turning combined with forward walking works partly.
   - A colleague's screen recording of rl_sar's simulator also shows clean sideways walking with lateral commands (vy = ±0.3 m/s).

   So the policy handles lateral and combined commands but not pure yaw at 0.5 rad/s.
4. **The left/right turning asymmetry** (4 % vs 15 %, with right varying between runs) suggests the policy's turning is marginal: small differences in the starting pose decide whether it gets going. In our first test harness the standing posture was slightly uneven (more weight on the FL + RR diagonal), which would fit this; worth checking on the real robot with the foot sensors.
5. **Walking backward has the least margin** (one torque-saturating stumble in four runs).
6. **Measurement lessons:**
   - Log timing must be checked against the robot's own clock; our first logger produced a fake 3 s "delay".
   - Joint order must be documented for every log source; ours mixed up left and right.

   Both are now handled automatically by the analysis, which reports and checks the alignment.
7. **Deployment lessons:**
   - Keyboard commands in rl_sar had no upper bound.
   - `rl_real_go2` ignored the keyboard whenever the remote's sticks were idle.

   Both are fixed by small patches, which need the deployment team's and mentors' agreement before real use.

## 5. Where a gap can come from

The literature groups reality-gap sources into dynamics, perception and sensing, actuation and control, and system design ([01 § 2](01-literature-review.md#2-what-causes-the-gap)). For our setup:

| Source | Owner | How we will detect it | Fingerprint in simulation (earlier one-factor sweep*) |
|---|---|---|---|
| Actuators (motor lag, friction, PD differences) | Part A | joint step/sine tests on the support; joint tracking RMSE while walking | Kp ±30 % changes stride frequency, phase between legs and torque |
| Latency | Part A | joint tests; yaw-rate tracking | 40 ms delay mainly worsens **turning** and raises power |
| Sensing (encoder and IMU noise, bias) | Part B | histograms of joint velocity, gyro, gravity vector, sim vs real | joint-encoder noise is the only factor that clearly worsens **speed tracking**; the policy is robust to gyro noise |
| Contact and friction | Part B | stride frequency, duty factor, slipping in video | friction mainly changes **stride frequency** and leg timing; speed tracking barely changes |
| Mass and payload | both | torque and power | +3 kg raises torque (+1.6 N·m RMS) and power (+5 W) |

\* These fingerprints come from our first test harness (a Python MuJoCo loop running the same policy, 23–24 Nov). Its absolute values (e.g. stride frequency computed differently) are not comparable with the tables above. Only the **direction** of each effect is used. The sweep is documented in the project history and can be repeated with run B if a real gap needs explaining.

**How we will use this table after robot day:** for each real − sim difference beyond the noise floor, check which row's pattern matches. For example:
- worse speed tracking with more power → sensing;
- different stride frequency with unchanged tracking → contact;
- worse turning with more power → latency (Part A).

## 6. Recommendations

Updated after the first real-robot session (30 Nov 2026, § 3). The "Evidence" column says what supports each point.

**For the next training round**

| # | Recommendation | Evidence |
|---|---|---|
| 1 | **On-the-spot turning:**<br>• add yaw-only commands to the training command distribution (a curriculum for turning in place);<br>• check the weight of the yaw-tracking reward against linear tracking | left turn fails in every sim and real run (≈ 1–4 % of the command); right turn reaches only 5–25 % |
| 2 | **Backward walking:**<br>• more backward commands;<br>• pushes while walking backward | real backward speed −15 % vs sim (forward −7 %); the only stumble in simulation was walking backward |
| 3 | **Actuator realism:**<br>• randomize or model actuator delay and damping;<br>• or train an actuator model from Part A's real joint data | Part A: real knees lag 11–26 ms more than simulated and need ~40 % more torque (fitted: ~2.5× friction, ~10 ms knee-only lag); real joint error while walking +29 %, torque +35 %, power +40 % |
| 4 | **Standing load:**<br>• add a reward term or check for spreading load evenly over the four feet when the command is zero;<br>• penalize sustained joint torque while standing | standing under the policy puts 11–16 N·m on two diagonal calves (FL + RR) and almost nothing on the other two, for the whole session; those two motors got hot. rl_sar's get-up pose spreads the load evenly |
| 5 | **Asymmetry and drift:** if § 3.5 item 5 shows that the drift comes from the robot, add per-leg variation (motor strength, joint offsets) to domain randomization | the real robot curves ~0.045 rad/s while walking straight; simulation does not; the FL calf is the slowest joint |
| 6 | Widen **friction** or **observation-noise** randomization only where the real data shows the matching fingerprint (§ 5) | so far, no fingerprint points to friction or sensor noise alone |

**For the deployment program (now)**

7. Keep the **command cap** and the **keyboard/stick fix** (or an equivalent), agreed with the deployment team. Both worked on the real robot.
8. **Let the robot lie down (`9`) when it isn't walking.** Long standing under the policy heats FL and RR. The session ended with a hardware-abnormality warning (slow red flash).

**For testing (next session)**

9. **Log motor temperature and battery voltage.** They're already in `rt/lowstate`; add them to `log_dds.py`.
10. **Calibrate the foot sensors** (record them with the robot lifted), so contact timing becomes usable.
11. **Repeat the 2 m trials with the robot facing the other way,** to separate robot drift from floor effects.
12. **Run 3 full L1 runs in a row** on the real robot (2 so far), plus the optional sideways segment (`A`/`D`).
13. For a better speed measurement than a stopwatch: floor marks + side video, or LiDAR odometry if the lab setup allows.

## 7. Limitations

- **Small real sample:** 2 complete L1 runs and 8 trials over 2 m, in one session on one floor. Enough to see clear differences (most are far bigger than the spread), not to give tight confidence intervals.
- **Real speed came from a stopwatch over 2 m from standstill,** not from a velocity sensor. It includes the start-up and the operator's reaction time; the simulated times use the same definition.
- **No temperature or battery logs,** so the heating and the red-light warning are linked to the leg loads only by hand-feel and timing, not by measurement.
- **Foot contact timing isn't usable yet** (sensor offset, § 3.3).
- **Simulation reference = run B on the same laptop the same day.** On another laptop, run B's forward speed was ~10 % lower (76 % vs 87 % of the command), so forward-speed differences smaller than that aren't counted as gap.
- **The fingerprint sweep came from an earlier harness.** Its directions are indicative, not quantitative.
- **Policy-level conclusions apply to this checkpoint only** (`himloco.pt`, md5 `80875bb…`).
