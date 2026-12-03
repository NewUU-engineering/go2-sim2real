# Go2 sim2real gap report: joint level (Part A)

*Part A of the task "Go2: research and measure the sim2real gap of the deployed walking policy" (Internship Program MD25010). Author: Samandar Karimov. Real-robot tests on 30 Nov 2026; analysis 2 Dec 2026.*

## Summary

- **The simulator models the Go2's motors well overall.** With the deployed gains (kp 40, kd 1), the simulated and real joint angles differ by 0.005–0.015 rad on average (0.3–0.8°), against test motions of 0.15–0.2 rad.
- **Communication delay is small.** In the fitted model, the hips and thighs need only 2 ms of extra command delay (one 500 Hz control step) to match the real robot.
- **The knees are the biggest gap, on all four legs.** The real knee responds 11–26 ms later than the simulated one, most at slow motions, and needs 40 % more torque for the same motion. In the fitted model that is about 2.5× the friction of Unitree's model plus a 10 ms lag that only the knees have.
- **Hips and thighs are better damped than the model.** They overshoot less after a step (9 % and 12 % instead of 18 % and 16 %) and don't build up at 4 Hz. About a third of the hip difference comes from how the robot was held (hanging, so the body could swing), not from the motor.
- **The fitted model (hanging body plus joint parameters fitted to one leg) cuts the gap by 40–60 % on all four legs.** It is the basis for the recommendations: higher damping and lower rotor inertia for hips and thighs, more friction and a short extra lag for the knees.

## Method

### Tests

The tests follow [protocol.md](protocol.md): on each of the 12 joints in turn, around the policy's standing pose, steps of ±0.2 rad and sines of 0.15 rad at 0.5, 1, 2 and 4 Hz, 73 s per leg. Control is joint PD at kp = 40, kd = 1 (the deployed HIMLoco policy's gains), with targets sent at 500 Hz by `joint_test.py`.

### Real-robot session

| | |
|---|---|
| Date and time | 30 Nov 2026, 18:45–18:57 |
| People | Samandar Karimov (operator), Asilbek Yallaboyev (supervising mentor), Marvarid Parmonova |
| Robot | Unitree Go2 EDU, battery at 3/4 |
| Laptop | Ubuntu 22.04 (native), wired to the robot (`enp55s0`, 192.168.123.99), workspace checked with `setup/check_env.sh` (19 OK, 0 to fix) |
| How it was held | hung from the G1 humanoid's lifting frame by a hook in the Go2's back handle, feet well clear of the floor. The body swung during the tests |
| Runs | FR 18:45, FL 18:51, RR 18:52, RL 18:54, FR again 18:56. All five ran the full 73 s with no stop |

![The Go2 hanging from the G1 frame](../results/real/joint_level/setup_hung.jpg)

The protocol planned a narrow support under the belly. The lab's G1 frame was used instead, with the supervising mentor present. Hanging lets the body swing, which the fixed-body simulation doesn't do, so the analysis below also uses a hanging model to separate that effect from the motors.

### Data quality

- **Timing:** the 500 Hz loop averaged 2.000 ms per step on every run; 99 % of steps took at most 2.65 ms, and at most 0.12 % were later than 3 ms. The robot's own clock advanced 2 ms on every row, so each command was paired with a fresh state.
- **No contact:** the foot sensors stayed at their no-load values for the whole of every run, so no foot touched anything.
- **Body swing:** the body rolled up to ±7° and pitched between −3° and +5°. Its rotation rate reached about 0.55 rad/s (95th percentile), most during the hip tests, which push the body sideways.
- **Repeatability:** the two front-right runs agree to a median of 0.2 ms in delay (at most 0.7 ms), 0.15 % in overshoot and 0.001 in amplitude ratio. The differences reported below are 10–100 times larger than this.

### Simulation models

All simulations run the same trajectory as the robot on Unitree's Go2 model in pure MuJoCo, with the physics stepped in lockstep with the commands (`sim_joint_test.py`), so they contain no software delay. Three versions are compared:

| Model | Body | Joint parameters |
|---|---|---|
| **Body fixed** (the baseline) | welded in the air | Unitree's: damping 0.1, rotor inertia (armature) 0.01, friction 0.2 N·m, no delay |
| **Body hanging** | hanging by a hook on the back handle from a 0.6 m cable, so it can swing like on the day | Unitree's |
| **Fitted model** | hanging | fitted to the real robot by `fit_model.py` (below) |

The fit searches, for each joint type (hip, thigh, knee), the command delay, damping, rotor inertia and friction that make the simulated angles match the real ones. It changes one parameter at a time over a grid and keeps the best value per joint type, as in PACE (Bjelonic et al. 2025). It used **only the first front-right run**; the other four runs check that the result holds for the other legs.

*History:* the first simulation baseline used Unitree's Python simulator at kp 20 / kd 0.5. That simulator's real-time loop added 10–20 ms of delay (found by Part B), so the baseline was replaced by the lockstep simulation at the deployed gains before the robot tests.

## Results

Averages over the four legs (the two front-right runs averaged first). Full per-test values: `../results/real/joint_level/metrics_long.csv`.

**Sines: amplitude ratio / delay (ms)**

| Joint | Model | 0.5 Hz | 1 Hz | 2 Hz | 4 Hz |
|---|---|---|---|---|---|
| Hip | simulation, body fixed | 0.98 / 41 | 1.00 / 35 | 1.06 / 34 | 1.19 / 43 |
| | **real robot** | **0.97 / 43** | **0.99 / 39** | **0.94 / 37** | **1.01 / 39** |
| | fitted model | 0.98 / 42 | 0.99 / 38 | 0.98 / 39 | 0.99 / 40 |
| Thigh | simulation, body fixed | 0.98 / 41 | 0.99 / 35 | 1.04 / 34 | 1.15 / 41 |
| | **real robot** | **0.98 / 43** | **0.99 / 38** | **1.00 / 37** | **1.05 / 40** |
| | fitted model | 0.98 / 42 | 0.98 / 38 | 1.01 / 37 | 1.02 / 40 |
| Knee (calf) | simulation, body fixed | 0.98 / 41 | 0.98 / 35 | 0.98 / 32 | 0.95 / 32 |
| | **real robot** | **0.94 / 67** | **0.96 / 51** | **0.99 / 44** | **1.01 / 43** |
| | fitted model | 0.96 / 68 | 0.96 / 52 | 0.97 / 44 | 0.96 / 42 |

**Steps (average of +0.2 and −0.2 rad)**

| Joint | Model | Rise time 10–90 % | Overshoot | Final error | Torque RMS |
|---|---|---|---|---|---|
| Hip | simulation, body fixed | 48 ms | 18.2 % | ±0.03 rad* | 1.36 N·m |
| | **real robot** | **49 ms** | **8.9 %** | **±0.03 rad*** | **1.30 N·m** |
| | fitted model | 50 ms | 7.1 % | ±0.03 rad* | 1.27 N·m |
| Thigh | simulation, body fixed | 48 ms | 16.0 % | −0.012 rad | 0.91 N·m |
| | **real robot** | **47 ms** | **12.5 %** | **−0.013 rad** | **0.85 N·m** |
| | fitted model | 48 ms | 8.8 % | −0.012 rad | 0.83 N·m |
| Knee (calf) | simulation, body fixed | 46 ms | 2.7 % | +0.005 rad | 0.55 N·m |
| | **real robot** | **50 ms** | **1.5 %** | **+0.003 rad** | **0.61 N·m** |
| | fitted model | 45 ms | 1.6 % | +0.005 rad | 0.55 N·m |

\* The hips sag about 0.03 rad under the leg's weight, outward on one side and inward on the other, equally in simulation and on the robot.

![Amplitude ratio and delay at each frequency](../results/real/joint_level/frequency_response.png)

![Front-right leg: hip step, hip at 4 Hz, knee step, knee at 0.5 Hz](../results/real/joint_level/overlay_FR.png)

What the results show:

1. **Hips and thighs follow almost exactly like the simulation at slow motions,** and are 1.5–3.5 ms later at 0.5–2 Hz. At 4 Hz they are no later at all, so the extra delay is not a fixed communication delay. The difference is in how they respond, not in when.
2. **Hips and thighs don't resonate on the real robot.** In simulation they overshoot steps by 16–18 % and their motion grows to 1.15–1.19× the command at 4 Hz. On the robot the overshoot is 9–12 % and the 4 Hz motion is 1.01–1.05×. The hip at 2 Hz even falls short (0.94).
3. **The knees lag much more than the simulation, and most at slow motions:** 26 ms more at 0.5 Hz, 16 ms at 1 Hz, 11–12 ms at 2 and 4 Hz. A pure delay would add the same time at every frequency. Extra lag that grows as the motion slows down is the signature of friction: a slow joint spends a larger share of its time stuck near its turning points. On top of that there is a constant part of about 10 ms.
4. **The knees work harder:** over all tests, the real knees need 40 % more torque (0.76 vs 0.54 N·m RMS) and 54 % more power for the same motion, and their tracking error is 34 % larger (0.047 vs 0.035 rad). The hips and thighs need 14–19 % less torque than in simulation, matching their smaller overshoot.

## Where the gap comes from

**Sim vs real angle RMS (rad):** average over a joint's tests, then over the four legs.

| Joint | Body fixed | Body hanging | Fitted model | Explained by the hanging | Explained by the fitted joint parameters | Left |
|---|---|---|---|---|---|---|
| Hip | 0.0080 | 0.0052 | 0.0038 | 35 % | 18 % | 47 % |
| Thigh | 0.0049 | 0.0044 | 0.0029 | 10 % | 31 % | 59 % |
| Knee | 0.0146 | 0.0147 | 0.0061 | 0 % | 59 % | 42 % |

![Sim vs real difference for the three models](../results/real/joint_level/gap_by_model.png)

**Fitted joint parameters** (`../results/real/joint_level/fitted_params.json`):

| Joint | Extra command delay | Damping (N·m·s/rad) | Rotor inertia (armature, kg·m²) | Friction (N·m) |
|---|---|---|---|---|
| Unitree's model (all joints) | 0 ms | 0.1 | 0.01 | 0.2 |
| Hip | 2 ms | 0.2 | 0.005 | 0.15 |
| Thigh | 2 ms | 0.2 | 0.005 | 0.15 |
| Knee | 10 ms | 0 | 0.01 | 0.5 |

**The fit holds for the other legs.** It used only the first front-right run (gaps there: hips 0.0035 rad, thighs 0.0029, knees 0.0058), yet the other four runs end up with the same small gap: hips 0.0037–0.0040 rad, thighs 0.0028–0.0030, knees 0.0055–0.0072.

How to read this:

- **The way the robot was held (hanging):** about a third of the hip gap (35 %) comes from the swinging body, not the motor. The hip pushes the leg sideways, the hanging body gives way a little, and that damps the hip's overshoot. It matters little for the thighs (10 %) and not at all for the knees.
- **Latency:** the fitted command delay for hips and thighs is 2 ms, one control step. So network and motor-driver latency is not a meaningful part of the gap. The knees' 10 ms can't be network delay either, because all 12 motors share the same network and the hips and thighs show only 2 ms. It has to come from the knee's own drive. The knee motor drives the joint through a higher gear ratio than the hip and thigh (torque limit 45 N·m against 24 N·m), so play or elasticity in that drive is a likely cause. This test can't confirm it.
- **Actuators:**
  - *hips and thighs:* about twice the model's damping and half its rotor inertia. Together they remove the resonance the model shows near 4 Hz.
  - *knees:* 2.5× the model's friction (0.5 instead of 0.2 N·m) plus the 10 ms lag. This explains the extra torque and the large delay at slow motions.
- **What is left (40–60 %):** the hanging model is simpler than the real setup; the real body swung more (±7° against ±5° in the model) and kept swinging between tests. The fit also uses one value per joint type and a 2 ms delay step, and doesn't model the motor driver's own PD loop, encoder resolution or backlash.

## Recommendations for the next training round

1. **Update the Go2 joint model used for training and evaluation:**
   - hips and thighs: damping 0.2, rotor inertia 0.005, friction 0.15;
   - knees: friction 0.5 and a knee-only command lag of about 10 ms.

   Better still, randomise around these values during training (damping 0.1–0.3, knee friction 0.3–0.7 N·m, knee lag 5–15 ms) rather than fixing them, because they come from one robot, one session and small motions.
2. **Don't spend randomisation on large communication delays.** This data shows about 2 ms for the joint commands; 0–5 ms is enough.
3. **Check the knees in the walking data (Part B).** If the knee lag matters for walking, the real knees should show a larger tracking error than the hips and thighs, compared with simulation. That links the two parts of the task.
4. **Repeat the joint tests** after firmware updates or motor service, under load if possible (the knees carry the body's weight when walking, which can change friction), and with a rigid support instead of hanging to remove the swing.

## Limitations

- **The robot hung and swung,** while the planned rigid support wasn't available. The hanging model only partly reproduces the swing. Its handle height (0.13 m) is estimated from photos, and the cable length doesn't matter above 0.6 m.
- **One robot, one session, one battery level (3/4).** Motor temperature wasn't recorded.
- **Small, unloaded motions** (±0.2 rad around the standing pose, feet in the air). Friction and delay under walking loads can differ.
- **Torque is the motor's own estimate** (`tau_est`), not a measured torque.
- **The fitted values are effective:** they make this model behave like this robot in these tests. They aren't datasheet values. The grid search is coarse (2 ms delay steps) and could miss a slightly better combination.

## How to reproduce

From `~/go2-sim2real/joint_level` with `(.venv)` active:

```bash
python make_fixed_scene.py ~/go2-sim2real/unitree_mujoco/unitree_robots/go2      # fixed and hanging models
python fit_model.py ~/go2-sim2real/unitree_mujoco/unitree_robots/go2/scene_hung.xml \
    ../results/real/joint_level/logs/real_FR_20261130_184554.csv.gz --rounds 3 \
    --out ../results/real/joint_level/fitted_params.json                           # about 3 min on 2 cores
python real_report.py ~/go2-sim2real/unitree_mujoco/unitree_robots/go2 ../results/real/joint_level/logs/real_*.csv.gz \
    --params ../results/real/joint_level/fitted_params.json --out ../results/real/joint_level
```

`real_report.py` writes `metrics_long.csv`, `summary.md` (the tables above) and the figures. A single run can be compared with the baseline as before: `python compare.py ../results/sim/joint_level/sim_all.csv.gz ../results/real/joint_level/logs/real_FR_20261130_184554.csv.gz --out report_FR`.

## Files

| Path | Contents |
|---|---|
| `../results/real/joint_level/logs/` | the five real-robot logs (gzip CSV, same columns as `go2_log.py`) |
| `../results/real/joint_level/fitted_params.json` | the fitted joint parameters |
| `../results/real/joint_level/metrics_long.csv`, `summary.md` | every metric for every test and model; the tables in this report |
| `../results/real/joint_level/*.png`, `setup_hung.jpg` | figures and the setup photo |
| `../results/sim/joint_level/` | the fixed-body simulation baseline (all 12 joints) with per-joint plots |
