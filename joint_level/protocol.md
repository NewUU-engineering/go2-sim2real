# Go2 joint-level sim2real test protocol (Part A)

*Task: "Go2: research and measure the sim2real gap of the deployed walking policy", Internship Program MD25010. Joint level by Samandar Karimov; the behaviour-level command script is Part B (Marvarid Parmonova).*

## Goal

Measure how differently each leg joint of the Go2 follows the same commands in Unitree's MuJoCo simulator and on the real robot, with contact and balance removed. The result shows how much of the sim2real gap comes from the actuators and from delays.

## Setup

**The robot rests on a narrow support under its belly, legs free.** A hanger is not needed: the test only needs the feet off the floor and the body still. The legs hang beside the body, so the support must be narrower than the belly, or the legs hit it. In Unitree's Go2 model, replaying the simulated leg motion (overshoot included), a support 8 cm wide and at most 20 cm long (front to back), centred under the body, leaves about 5 cm to the legs at their closest (during the hip steps); 20 cm wide hits them. The legs reach about 32 cm below the belly, so the narrow part must be at least 40 cm tall; below that it can be wide, for example a wooden block clamped to a sturdy table. The body is strapped to the support so it cannot slide or tip. This matches the "fixed base, legs in the air" setup used in the literature (Tan et al. 2018, Hwangbo et al. 2019, PACE 2025). **The supervisor approves the support before the first real-robot run.** *On robot day (30 Nov 2026) no narrow support was at hand, and the robot was hung from the G1 humanoid's lifting frame by a hook in its back handle instead, with the mentor present. The body swung during the tests; the report separates that effect with a hanging model (`scene_hung.xml`).*

**In the simulator** the body is fixed in the air (`make_fixed_scene.py`). `sim_joint_test.py` runs the same trajectory at the same gains in pure MuJoCo, stepping the physics in lockstep with the 500 Hz commands. Unitree's Python simulator is not used for the baseline: its real-time loop adds 10–20 ms of software delay (checked independently by Part B and by rerunning in lockstep), which would make the real robot's latency look smaller.

**Controller:** joint PD control at the gains of the deployed walking policy, HIMLoco in rl_sar: kp = 40, kd = 1 (confirmed by Part B in rl_sar's HIMLoco config; the scripts' default).

## Test signals

Every joint of the leg under test, one joint at a time, around the home pose (Unitree's standing pose: hip ±0.1, thigh 0.8 front / 1.0 rear, calf −1.5 rad):

| Segment | Target | Duration |
|---|---|---|
| ramp, home | smooth move from the current pose to home, then hold | 3 s + 1 s |
| step+ | home + 0.2 rad | 1.5 s |
| step− | home − 0.2 rad | 1.5 s |
| sine 0.5 Hz | home + 0.15 sin(2π·0.5·t) | 6 s |
| sine 1 Hz | same, 1 Hz | 3 s |
| sine 2 Hz | same, 2 Hz | 2 s |
| sine 4 Hz | same, 4 Hz | 2 s |
| rest | home, between all segments | 1 s |

One leg takes 73 s; all four legs take 280 s. Every target is clipped 0.1 rad inside the joint limits of Unitree's Go2 model.

## People and safety

- **Operator:** at the laptop, ready to press **Ctrl+C**. During low-level control the Go2's remote is not in charge, so Ctrl+C is the stop: it switches all motors to damping.
- **Spotter:** watches the legs and the strap, calls "STOP", and knows how to power off the Go2 at its battery.
- **Everyone else:** at least 2 m back. No hands near the legs while the test runs.
- **Automatic stops** in `joint_test.py`: any joint more than 0.8 rad away from its target (something blocked), or no state message for 0.1 s (lost connection). Both switch to damping.
- Start with one leg (FR) and watch the first run completely before running the others.

## Procedure

**Simulator (first, as the baseline)**
1. Make the fixed-body model (README, "Setup").
2. `python sim_joint_test.py ~/go2-sim2real/unitree_mujoco/unitree_robots/go2/scene_fixed.xml --leg all`. The result is the same on every computer; the one in `../results/sim/joint_level/` can be used directly.
3. `python compare.py logs/simpure_all_<time>.csv --out report_sim`, and check the plots.

**Real robot**
1. With the robot on the floor, power it on. It stands up by itself.
2. Connect the laptop by Ethernet (laptop address 192.168.123.99/24) and find the interface name with `ip a`.
3. `python joint_test.py --iface <interface> --leg FR`. The script makes the robot lie down and switches off its built-in walking controller. The legs go limp.
4. Two people lift the robot onto the support, hands on the body and not on the legs, and strap it down. Check that the feet are clear of the floor, and gently swing each leg by hand to check it does not touch the support (no commands are sent until Enter).
5. Everyone steps back. The operator presses Enter. The legs move to the home pose over 3 s, then the tests run.
6. At the end, or on any stop, the motors go into damping for 2 s and the log is saved.
7. Repeat steps 3, 5 and 6 for FL, RR and RL; the robot stays on the support. Run FR twice to check that results repeat.
8. Lift the robot off the support and lay it on the floor. If Part B follows, it can start straight away: `rl_real_go2` needs Unitree's walking controller off, and it is already off. Otherwise power the robot off and on again to get normal walking back.
9. Compare: `python compare.py ../results/sim/joint_level/sim_all.csv.gz logs/real_FR_<time>.csv --out report_FR`.

## Data and metrics

Each run writes one CSV in the shared format (README, "Log format"). `compare.py` computes, for every joint and test:

| Metric | Tests | What it shows |
|---|---|---|
| Tracking RMS | all | how far the joint is from its target on average |
| Rise time (10–90 %), overshoot | steps | how fast and how springy the joint responds |
| Final error | steps | steady offset, e.g. from gravity on the leg with soft gains |
| Amplitude ratio, delay | sines | how much of the motion arrives, and how late, at each frequency |
| Torque RMS, mean power | all | how hard the motor works |
| Sim vs real angle RMS | all | the gap itself: the difference between the two runs |

It also saves an overlay plot per joint (command, simulator, real robot).

## Analysis plan

- A **delay that is larger on the real robot at every frequency** points to communication and processing latency.
- An **amplitude ratio and overshoot that differ mostly at 2–4 Hz** point to damping and rotor inertia (armature).
- A **larger final error or flat tops on the real robot's sines** point to friction.
- In the simulator these map to the joint parameters `damping`, `armature` and `frictionloss` in `go2.xml`, plus a command delay. That is the parameter set fitted by PACE (Bjelonic et al. 2025). Fitting them to the real data is the main recommendation for the next training round.
