# 01 · Literature review: measuring and reducing the sim-to-real gap in legged locomotion

> **Authors:** Marvarid Parmonova (behaviour level, Part B) and Samandar Karimov (joint level, Part A).
> **Status (2 Dec 2026):** complete. Sections marked **[Part A]** were written by Samandar Karimov (merged from `joint_level/literature-review-joint-level.md`); sections marked **[Part B]** by Marvarid Parmonova.
> **Context:** written for the NewUU Go2 sim2real task. The policy under study is rl_sar's HIMLoco Go2 policy; our measurements are in [05-sim-results-and-gap-report.md](05-sim-results-and-gap-report.md).

## 1. Scope and how to read this review

A walking policy for a legged robot is usually trained in simulation and then run on the real robot. The **sim-to-real gap** (or **reality gap**) is the difference between how the policy behaves in simulation and how it behaves on hardware. This review answers three practical questions for a team that has a trained policy and a real robot:

1. **What causes the gap?** (§ 2)
2. **How do you measure it?** At joint level, on a hanging robot (§ 3.1), and at behaviour level, with the robot walking (§ 3.2). Then: which numbers to report (§ 3.3).
3. **How do you reduce it?** On the actuator and model side (§ 4.1) and on the training side (§ 4.2).

§ 5 covers good practice for reproducible experiments, and § 6 lists what we took from all this for our own Go2 tests. Repositories and tools are in § 7.

**Where to start reading:** two recent surveys are the best entry points:
- Aljalbout et al., *The Reality Gap in Robotics* [1], for causes, solutions and evaluation metrics across robotics;
- Ha et al. [2], for learning-based legged locomotion in particular.

## 2. What causes the gap

The reality gap is not one problem but many small mismatches. Aljalbout et al. [1] group them into four families. A recent tutorial chapter on bipedal sim-to-real [3] lists a similar set: robot dynamics, contact modelling, state estimation and the numerical solver.

| Family | Examples for a quadruped like the Go2 | Where we test it |
|---|---|---|
| **Dynamics and contact** | link masses and inertias, foot–ground friction, soft vs rigid contact, solver approximations | behaviour level (stride frequency, duty factor, slipping) |
| **Actuation and control** | motor torque–speed limits, gearbox friction and backlash, PD gains realised by the motor driver, motor lag | joint level (step and sine response) |
| **Perception and sensing** | encoder noise, IMU noise and bias, IMU mounting, missing signals (no body velocity on the real robot) | behaviour level (distributions of observations) |
| **System design and timing** | control-loop latency, communication delays, different update rates, software differences between sim and real programs | both levels; sim-to-sim check across software paths |

Two consequences shape how experiments should be designed:
- the gap must be **taken apart by source**;
- a single "it walks worse on the real robot" observation cannot tell you what to fix.

That is why the task asks for both joint-level and behaviour-level tests.

## 3. How the gap is measured

### 3.1 Joint level: the robot hanging **[Part A]**

When the same joint command is sent to a simulated and a real Go2, the joints move differently. Part of the difference comes from the actuators. A typical simulator turns the PD command into torque instantly and exactly. A real motor adds a delay, friction, rotor inertia, gearbox losses, torque limits and sensor noise.

**Test setup: base fixed, legs in the air.** Most studies remove contact from the problem: they hang the robot or fix its base, let the legs swing freely, send the same joint commands to the real robot and the simulator, and compare the encoder readings.

| Paper | Robot | Excitation signal | Data collected |
|---|---|---|---|
| Tan et al. 2018 [14] | Minitaur | a sine trajectory on one motor; a one-step PWM spike to measure latency | motor angle; latency 3 ms in the motor's PD loop, 15–19 ms through the controller on the Jetson TX2 |
| Hwangbo et al. 2019 [13] | ANYmal | sine foot trajectories, 5–10 cm amplitude, 1–25 Hz, plus manual pushes | over a million samples at 400 Hz, collected in under 4 minutes |
| Fey et al. 2025 [30] | Unitree B2 with Z1 arm | square and sine waves, one actuator at a time, 12 amplitude/frequency pairs; Gaussian noise on all joints | about 50 s per actuator plus 5 min of noise; a held-out throw trajectory for testing |
| Bjelonic et al. 2025 (PACE) [4] | ANYmal, TYTAN, MINIMAL and others | multi-joint chirps from 0.1 to 10 Hz with the base fixed | about 20 s of encoder data per robot; validated on unseen gains, trajectories and random steps |

The excitation has to cover a wide range of frequencies. Hwangbo et al. stress that the excitation must span a broad frequency band, and PACE lists the limited bandwidth of suspended setups as a limitation. Steps and slow sines alone are not enough: faster sines or a chirp are needed to show delay and damping.

**Comparing sim and real:**
- **Replay:** the commands logged on the real robot are replayed open-loop in the simulator, so both runs receive identical inputs (PACE [4]; ASAP [24] does the same with whole-body motions on a Unitree G1).
- **Joint position error:** the mean-squared or RMS difference between real and simulated joint angles over the same command sequence, the main metric in PACE and in Fey et al.
- **Phase portraits:** PACE plots position error against velocity error; points near the origin mean a small gap.
- **Step response:** rise time, overshoot and steady-state error for a step target.
- **Sine response:** amplitude ratio and phase lag at each frequency, which show how the joint behaves as the motion gets faster. The lag between command and motion gives the delay.
- **Torque:** the PD torque the controller asked for against the torque the motor reports. Hwangbo et al. report 0.74 N·m RMS error for their learned actuator model against 3.55 N·m for an ideal motor model.
- **Long rollouts:** Fey et al. found that a learned actuator model that fits short windows can still drift over 5-minute rollouts, so they check long rollouts too.

### 3.2 Behaviour level: the robot walking **[Part B]**

The policy, the commands and the code are the same in both worlds; only the "physics + sensors" box changes. The behaviour-level gap is the difference in **what the robot does**: how fast it goes, how it steps, how much power it uses, whether it falls.

**Test designs used in the literature:**

1. **Same command script, sim and real.**
   - A fixed sequence of forward, backward, turn and stop segments, run in both worlds.
   - Compare per-segment means and tracking errors after a settle time.
   - Repeat several times per platform: the run-to-run spread is the noise floor.
   - Berkeley Humanoid [5] compares tracking error in sim and on hardware over the same operator-driven trial. A Unitree quadruped test-and-evaluation study [6] measures overshoot, settling time and steady-state error of forward velocity in both.
2. **Offline replay of real observations through the policy.**
   - Feed logged real observations into the same network offline and compare its outputs with the actions logged on the robot.
   - A mismatch points to a **pipeline bug** (scaling, joint order, history order, quaternion convention), not to physics.
   - These bugs must be fixed first, because no physics tuning can fix a wiring error. We met this class of problem ourselves: a left/right joint-order mix-up between two logs ([T-19](04-troubleshooting.md#t-19)).
3. **Per-signal distribution comparison.**
   - Histogram each observation (gyro, gravity vector, joint velocity, previous action) in sim and real during the same segment type.
   - Wider real histograms point to sensing noise; shifted means point to bias or calibration.
   - Recent work on the Go2 matches the *distributions* of proprioceptive data between sim and real instead of time-aligned trajectories [7].
4. **Sim-to-sim first.**
   - Before hardware, run the policy in a second simulator or model.
   - unitree_rl_gym's workflow is train → play → sim-to-sim in MuJoCo → real [8].
   - Differences between simulators show how sensitive the metrics are to modelling choices, and give a lower bound on the gap that is not caused by the real world.

**The practical catch: body velocity.**
- Velocity tracking needs the robot's true body velocity, which a real robot does not measure directly.
- When rl_sar controls the Go2 in low-level mode, Unitree's own state estimator (sport mode) is off, so no velocity is published.
- The Go2 distribution-matching study [7] notes the same problem for tracking metrics and uses constant-velocity trials measured by hand.

Options, from simplest to best:
- floor marks + video (distance ÷ time);
- yaw rate from the IMU gyro (good on hardware);
- leg odometry computed with the same code on sim and real logs;
- the policy's own velocity estimate (HIMLoco estimates it internally [9]);
- external tracking (motion capture or LiDAR odometry).

### 3.3 What to report: metrics

Three families of metrics appear in the literature. Aljalbout et al. [1] separate metrics that describe **the gap itself** (how different are sim and real?) from metrics for **transfer performance** (how well does the policy do on the real robot?); both are needed.

| Family | Idea | Typical numbers | Examples |
|---|---|---|---|
| **Tracking / trajectory error** | same commands in both worlds; compare tracking of commanded velocity or the trajectories directly | vx / vy / yaw-rate RMSE, overshoot, settling time, steady-state error | [5], [6], [10] |
| **Distribution distance** | compare sim and real rollouts as distributions; no time alignment needed | Wasserstein distance, MMD, KL divergence | [7], [10] |
| **Predictivity** | across several policies or settings, does a better sim score predict a better real score? | Sim-vs-Real Correlation Coefficient (SRCC) | Kadian et al. [11]; reviewed in [1], [12] |

For a single policy, as in our study, tracking errors and per-segment means are the main numbers. Gait metrics (stride frequency, duty factor, phase between legs), torque, power and falls complete the picture. Every metric should be reported as **sim / real / difference with the run-to-run spread**.

## 4. How the gap is reduced

Methods fall into two complementary philosophies [3]:
- **make the simulator more like reality** (model-centric: identification, actuator models, calibration);
- **make the policy robust to the differences** (policy-centric: randomization, adaptation, estimation).

Most successful systems combine both.

### 4.1 Actuator and model side **[Part A]**

| Method | Idea | Data needed | Example |
|---|---|---|---|
| **Analytic motor model + measured latency** | replace the simulator's ideal position control with a DC motor model (back-EMF, torque saturation) and add the measured delay | motor datasheet, a friction test, a latency test | Tan et al. 2018 [14]: without the motor model or the latency model the controllers did not work on the robot |
| **Actuator network** | a small neural network predicts joint torque from the recent history of position error and velocity, and runs inside the simulator | real joint torques (torque sensors or motor current) | Hwangbo et al. 2019 [13] on ANYmal; the authors report that weeks of tuning an analytic model had not succeeded |
| **Unsupervised actuator network** | reinforcement learning trains a residual torque that makes the simulated joints follow the real encoder data, with a 100 ms history | encoder data only | Fey et al. 2025 [30] on a Unitree B2 arm; stayed accurate on long rollouts where a supervised actuator network diverged |
| **System identification of a few physical parameters** | fit armature (rotor inertia), viscous damping, Coulomb friction and a position offset per joint, plus one global command delay, by optimisation (CMA-ES) | about 20 s of in-air encoder data | PACE, Bjelonic et al. 2025 [4]: matched the actuator network on ANYmal without torque sensors; SPI-Active [15] adds active exploration for Go2 and G1 |
| **Simulator adaptation from proprioception** | adapt joint friction and armature, or a small residual network, so that the distribution of simulated joint data matches the real one; then fine-tune the policy | under 5 minutes of joint data from a nominal policy on the robot | Dao and Fern 2026 [7], on a Unitree Go2 |
| **Delta action model** | learn a correction to the policy's actions that makes the simulator reproduce real motions, then fine-tune the policy in the corrected simulator | real motion data | ASAP, He et al. 2025 [24], on a Unitree G1 |
| **PD gain matching** | use the same stiffness (kp), damping (kd) and control rate in simulation as on the robot; a mismatch is itself a source of the gap; careful choices can even transfer without randomization (Xie et al. [16]) | the deployment configuration | Unitree's Go2 training config [8] uses kp 20, kd 0.5; rl_sar's Go2 configs use kp 20 / kd 0.5 (robot_lab) or kp 40 / kd 1 (himloco). The deployed policy is HIMLoco, so our tests use kp 40, kd 1 |
| **Latency and noise modelling** | delay the commands and add noise to the observations in simulation, at measured values or randomised over a range | a latency measurement; sensor noise levels | Tan et al. 2018 randomised latency from 0 to 40 ms; Fey et al. randomised the policy lag from 0 to 6 control steps |

The methods differ mainly in the data they need. Actuator networks give the most accurate torques but need torque measurements. Fitting a few physical parameters needs only encoder data and a short in-air test, and the result stays interpretable: the fitted friction or delay value says where the gap comes from. MuJoCo exposes armature, damping and friction loss as joint attributes [31], so the PACE parameter set plus a command delay can be fitted directly in our simulator. Part A did this with its real data (`joint_level/fit_model.py`).

### 4.2 Training side **[Part B]**

| Method | Core idea | Key papers | Relevance to our HIMLoco Go2 policy |
|---|---|---|---|
| **Domain (dynamics) randomization** | randomize masses, friction, motor strength, latency, pushes during training, so the real robot looks like one more random sample | Peng et al. 2018 [17]; Tan et al. 2018 [14] | HIMLoco / legged_gym already randomize friction, mass and pushes; measured gaps tell us which ranges to widen |
| **"Is randomization needed at all?"** | modelling choices such as gains matter as much as randomization | Xie et al. 2020 [16] | check gains and loop timing before adding randomness |
| **Automated randomization design** | a language model proposes rewards and randomization ranges, checked in simulation | DrEureka 2024 [18] | optional, advanced |
| **Teacher–student (privileged learning)** | a teacher trained with privileged information (terrain, friction) is imitated by a student that sees only proprioceptive history | Lee et al. 2020 [19] | background for RMA and HIMLoco |
| **Rapid Motor Adaptation (RMA)** | an adaptation module estimates hidden "extrinsics" (mass, friction, motor strength) from recent history at run time | Kumar et al. 2021 [20] | same family as our policy |
| **Concurrent / implicit estimators** | train a state estimator (velocity, contacts) or an implicit context jointly with the policy | Ji et al. 2022 [21]; DreamWaQ 2023 [22]; **HIMLoco 2024 [9]** | **our policy.** HIMLoco estimates body velocity plus a latent from 6 steps of proprioception. Its velocity estimate is a free sim-vs-real diagnostic: trained only in sim, a growing error on hardware means out-of-distribution observations |
| **Real-to-sim calibration** | use real rollouts to tune simulator parameters or distributions, then retrain or fine-tune | SimOpt 2019 [23]; ASAP 2025 [24]; Go2 distribution matching 2026 [7]; RSR loop 2025 [10] | our one-factor "fingerprint" sweeps are the manual first step of this |
| **Gait-conditioned policies** | train over a family of gaits and tune the gait on the robot without retraining | Walk These Ways 2022 [25] | if real stride frequency or contact timing differ |

## 5. Good practice for reproducible experiments

Benchmarking work in legged robotics argues for three ingredients:
- a **standard protocol**;
- **performance indicators computed by shared scripts**;
- **published data**, so that other groups can reproduce and compare [26], [27].

Eurobench, for example, ships scoring software that turns uploaded experiment data into the same indicators for every lab [26]. IEEE Robotics & Automation Magazine has accepted "R-articles" since 2017, which must come with datasets and complete code [26].

How our study applies this:
- **one command script** for every platform;
- **one logger and one analysis script** for sim and real, with the same columns;
- **all raw logs, metrics and plots** saved per run, with the code version and policy checksum in each run's notes;
- **a step-by-step reproduction guide and a troubleshooting log**, so another student can repeat the experiment ([03](03-reproduction-guide.md), [04](04-troubleshooting.md)).

## 6. What we take from this for the Go2 study

1. **Separate the sources.** Joint tests on a hanging robot (actuators, latency) and walking tests (sensing, contact) answer different questions. Do the joint tests first.
2. **Same script, same code, same metrics** on every platform. Report sim / real / difference **with the run-to-run spread**.
3. **Rule out pipeline and measurement errors before blaming physics.** Check observation scaling and joint order, and check the logger's timing against the robot's clock. Both bit us in simulation already.
4. **Do a sim-to-sim check.** Two simulators with the same model gave the same behaviour within ~3 %, so the simulator choice is not a gap source for us.
5. **Attribute gaps with fingerprints.** Change one simulator parameter at a time and see which one reproduces the pattern of real-minus-sim differences. This points to the training-side fix: widen friction randomization, add observation noise, model latency, or change the command curriculum (e.g. for on-the-spot turning).

## 7. Tools and repositories

- **rl_sar:** sim-to-sim and sim-to-real deployment framework (our deployment), https://github.com/fan-ziqi/rl_sar
- **HIMLoco:** training code of our policy, https://github.com/OpenRobotLab/HIMLoco
- **legged_gym:** massively parallel RL training [28], https://github.com/leggedrobotics/legged_gym
- **unitree_rl_gym:** Isaac Gym → MuJoCo sim-to-sim → real, including the Go2, https://github.com/unitreerobotics/unitree_rl_gym
- **unitree_mujoco:** MuJoCo simulator speaking the same DDS interface as the real robot, https://github.com/unitreerobotics/unitree_mujoco
- **MuJoCo Playground:** open-source sim-to-real RL on MJX [29], https://playground.mujoco.org
- **MuJoCo Menagerie Go2 model:** https://github.com/google-deepmind/mujoco_menagerie/tree/main/unitree_go2
- **Walk These Ways:** https://github.com/Improbable-AI/walk-these-ways
- **DrEureka:** https://github.com/eureka-research/DrEureka
- **The Reality Gap survey website:** https://robotics-reality-gap.github.io/

## References

1. Aljalbout et al., *The Reality Gap in Robotics: Challenges, Solutions, and Best Practices*, Annual Review of Control, Robotics, and Autonomous Systems (to appear 2026), https://arxiv.org/abs/2510.20808
2. Ha, Lee, van de Panne, Xie, Yu, Khadiv, *Learning-based Legged Locomotion: State of the Art and Future Perspectives*, 2024, https://arxiv.org/abs/2406.01152
3. *Sim-to-Real Transfer in Deep Reinforcement Learning for Bipedal Locomotion* (book chapter), 2025, https://arxiv.org/abs/2511.06465
4. Bjelonic, Tischhauser, Hutter, *Towards Bridging the Gap: Systematic Sim-to-Real Transfer for Diverse Legged Robots* (PACE), 2025, https://arxiv.org/abs/2509.06342
5. Liao et al., *Berkeley Humanoid: A Research Platform for Learning-based Control*, 2024, https://arxiv.org/abs/2407.21781
6. *Test and Evaluation of Quadrupedal Walking Gaits through Sim2Real Gap Quantification*, 2022, https://arxiv.org/abs/2201.01323
7. Dao, Fern, *Simulator Adaptation for Sim-to-Real Learning of Legged Locomotion via Proprioceptive Distribution Matching* (Go2), 2026, https://arxiv.org/abs/2604.11090
8. Unitree Robotics, *unitree_rl_gym*, https://github.com/unitreerobotics/unitree_rl_gym
9. Long et al., *Hybrid Internal Model: Learning Agile Legged Locomotion with Simulated Robot Response* (HIMLoco), ICLR 2024, https://arxiv.org/abs/2312.11460
10. *A Real-Sim-Real (RSR) Loop Framework for Generalizable Robotic Policy Transfer*, 2025, https://arxiv.org/abs/2503.10118
11. Kadian et al., *Sim2Real Predictivity: Does Evaluation in Simulation Predict Real-World Performance?*, RA-L 2020, https://arxiv.org/abs/1912.06321
12. Muratore et al., *Robot Learning from Randomized Simulations: A Review*, 2021, https://arxiv.org/abs/2111.00956
13. Hwangbo et al., *Learning Agile and Dynamic Motor Skills for Legged Robots*, Science Robotics 2019, https://arxiv.org/abs/1901.08652
14. Tan et al., *Sim-to-Real: Learning Agile Locomotion for Quadruped Robots*, RSS 2018, https://arxiv.org/abs/1804.10332
15. Sobanbabu, He, He, Yang, Shi, *Sampling-Based System Identification with Active Exploration for Legged Robot Sim2Real Learning* (SPI-Active), 2025, https://arxiv.org/abs/2505.14266
16. Xie et al., *Dynamics Randomization Revisited: A Case Study for Quadrupedal Locomotion*, ICRA 2021, https://arxiv.org/abs/2011.02404
17. Peng, Andrychowicz, Zaremba, Abbeel, *Sim-to-Real Transfer of Robotic Control with Dynamics Randomization*, ICRA 2018, https://arxiv.org/abs/1710.06537
18. Ma et al., *DrEureka: Language Model Guided Sim-To-Real Transfer*, RSS 2024, https://arxiv.org/abs/2406.01967
19. Lee, Hwangbo, Wellhausen, Koltun, Hutter, *Learning Quadrupedal Locomotion over Challenging Terrain*, Science Robotics 2020, https://arxiv.org/abs/2010.11251
20. Kumar, Fu, Pathak, Malik, *RMA: Rapid Motor Adaptation for Legged Robots*, RSS 2021, https://arxiv.org/abs/2107.04034
21. Ji, Mun, Kim, Hwangbo, *Concurrent Training of a Control Policy and a State Estimator for Dynamic and Robust Legged Locomotion*, RA-L 2022, https://arxiv.org/abs/2202.05481
22. Nahrendra, Yu, Myung, *DreamWaQ: Learning Robust Quadrupedal Locomotion with Implicit Terrain Imagination via Deep Reinforcement Learning*, ICRA 2023, https://arxiv.org/abs/2301.10602
23. Chebotar et al., *Closing the Sim-to-Real Loop: Adapting Simulation Randomization with Real World Experience* (SimOpt), ICRA 2019, https://arxiv.org/abs/1810.05687
24. He et al., *ASAP: Aligning Simulation and Real-World Physics for Learning Agile Humanoid Whole-Body Skills*, 2025, https://arxiv.org/abs/2502.01143
25. Margolis, Agrawal, *Walk These Ways: Tuning Robot Control for Generalization with Multiplicity of Behavior*, CoRL 2022, https://arxiv.org/abs/2212.03238
26. Remazeilles et al., *Making Bipedal Robot Experiments Reproducible and Comparable: The Eurobench Software Approach*, Frontiers in Robotics and AI 2022, https://doi.org/10.3389/frobt.2022.951663
27. Torricelli et al., *Editorial: Assessing Bipedal Locomotion: Towards Replicable Benchmarks for Robotic and Robot-Assisted Locomotion*, Frontiers in Neurorobotics 2019, https://doi.org/10.3389/fnbot.2019.00086
28. Rudin, Hoeller, Reist, Hutter, *Learning to Walk in Minutes Using Massively Parallel Deep Reinforcement Learning*, CoRL 2021, https://arxiv.org/abs/2109.11978
29. Zakka et al., *MuJoCo Playground*, RSS 2025, https://arxiv.org/abs/2502.08844
30. Fey, Margolis, Peticco, Agrawal, *Bridging the Sim-to-Real Gap for Athletic Loco-Manipulation*, 2025, https://arxiv.org/abs/2502.10894
31. MuJoCo modeling documentation (joint `armature`, `damping`, `frictionloss`), https://mujoco.readthedocs.io/en/stable/modeling.html
