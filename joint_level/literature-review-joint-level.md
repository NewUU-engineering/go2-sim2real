# Go2 sim2real gap: literature review, joint level

*Part A of the literature review for the task "Go2: research and measure the sim2real gap of the deployed walking policy". Written by Samandar Karimov. Part B, on the behaviour level, is written by Marvarid Parmonova.*

When the same joint command is sent to a simulated and a real Go2, the joints move differently. Part of the difference comes from the actuators. A typical simulator turns the PD command into torque instantly and exactly. A real motor adds a delay, friction, rotor inertia, gearbox losses, torque limits and sensor noise. This review covers how papers measure that joint-level gap, and the actuator-side methods used to reduce it.

## 1. How the joint-level gap is measured

### 1.1 Test setup: base fixed, legs in the air

Most studies remove contact from the problem. They hang the robot or fix its base, and let the legs swing freely. Then they send the same joint commands to the real robot and to the simulator, and compare the encoder readings.

| Paper | Robot | Excitation signal | Data collected |
|---|---|---|---|
| Tan et al. 2018 | Minitaur | A sine trajectory on one motor; a one-step PWM spike to measure latency | Motor angle; latency 3 ms in the motor's PD loop, 15–19 ms through the controller on the Jetson TX2 |
| Hwangbo et al. 2019 | ANYmal | Sine foot trajectories, 5–10 cm amplitude, 1–25 Hz, plus manual pushes | Over a million samples at 400 Hz, collected in under 4 minutes |
| Fey et al. 2025 | Unitree B2 with Z1 arm | Square and sine waves, one actuator at a time, 12 amplitude/frequency pairs; Gaussian noise on all joints | About 50 s per actuator plus 5 min of noise; a held-out throw trajectory for testing |
| Bjelonic et al. 2025 (PACE) | ANYmal, TYTAN, MINIMAL and others | Multi-joint chirps from 0.1 to 10 Hz with the base fixed | About 20 s of encoder data per robot; validated on unseen gains, trajectories and random steps |

The excitation has to cover a wide range of frequencies. Hwangbo et al. write that "the excitation must cover a wide range of frequency spectra", and PACE lists the limited bandwidth of suspended setups as a limitation. In practice this means steps and slow sines alone are not enough: faster sines or a chirp are needed to show delay and damping.

### 1.2 Comparing sim and real

- **Replay:** the commands logged on the real robot are replayed open-loop in the simulator, so both runs receive identical inputs (PACE; ASAP by He et al. 2025 does the same with whole-body motions on a Unitree G1).
- **Joint position error:** the mean-squared or RMS difference between real and simulated joint angles over the same command sequence. This is the main metric in PACE and in Fey et al.
- **Phase portraits:** PACE plots the position error against the velocity error. Points near the origin mean a small gap.
- **Step response:** rise time, overshoot and steady-state error for a step target.
- **Sine response:** amplitude ratio and phase lag at each frequency, which together show how the joint behaves as the motion gets faster. The lag between command and motion gives the delay.
- **Torque:** the PD torque the controller asked for against the torque the motor reports. Hwangbo et al. report 0.74 N·m RMS error for their learned actuator model against 3.55 N·m for an ideal motor model.
- **Long rollouts:** Fey et al. found that a learned actuator model that fits short windows can still drift over 5-minute rollouts, so they check long rollouts too.

## 2. Actuator-side methods to reduce the gap

| Method | Idea | Data needed | Example |
|---|---|---|---|
| Analytic motor model and measured latency | Replace the simulator's ideal position control with a DC motor model (back-EMF, torque saturation), and add the measured delay | Motor datasheet, a friction test, a latency test | Tan et al. 2018: the authors report that without the motor model or the latency model the controllers did not work on the robot |
| Actuator network | A small neural network predicts joint torque from the recent history of position error and velocity (at t, t−0.01 s, t−0.02 s) and runs inside the simulator | Real joint torques, so torque sensors or motor current | Hwangbo et al. 2019 on ANYmal. The authors had tuned an analytic model "for more than a week without much success" |
| Unsupervised actuator network | Reinforcement learning trains a residual torque that makes the simulated joints follow the real encoder data, with a 100 ms history | Encoder data only, no torque sensor | Fey et al. 2025 on a Unitree B2 arm. It stayed accurate on long rollouts where a supervised actuator network diverged |
| System identification of a few physical parameters | Fit armature (rotor inertia), viscous damping, Coulomb friction and a position offset for each joint, plus one global command delay, by optimisation (CMA-ES) | About 20 s of in-air encoder data | PACE, Bjelonic et al. 2025. It matched the actuator network on ANYmal without torque sensors |
| Simulator adaptation from proprioception | Adapt joint friction and armature, or a small residual network, so that the distribution of simulated joint data matches the real one; then fine-tune the policy | Under 5 minutes of joint data from a nominal policy on the robot | Dao and Fern 2026, on a Unitree Go2 |
| Delta action model | Learn a correction to the policy's actions that makes the simulator reproduce real motions, then fine-tune the policy in the corrected simulator | Real motion data | ASAP, He et al. 2025, on a Unitree G1 |
| PD gain matching | Use the same stiffness (kp), damping (kd) and control rate in simulation as on the robot. A mismatch is itself a source of the gap | The deployment configuration | Unitree's Go2 training config uses kp = 20, kd = 0.5 and a policy update every 4 physics steps. rl_sar's Go2 configs use kp = 20, kd = 0.5 (robot_lab) or kp = 40, kd = 1 (himloco), at 200 Hz. The deployed policy is HIMLoco, so the tests use kp = 40, kd = 1 |
| Latency and noise modelling | Delay the commands and add noise to the observations in simulation, either at measured values or randomised over a range | A latency measurement; sensor noise levels | Tan et al. 2018 randomised latency from 0 to 40 ms. Fey et al. randomised the policy lag from 0 to 6 control steps |

The methods differ mainly in what data they need. Actuator networks give the most accurate torques but need torque measurements. Fitting a few physical parameters needs only encoder data and a short in-air test, and the result stays interpretable: the fitted friction or delay value says where the gap comes from. Dao and Fern show that parameter fitting and residual networks also work on the Go2.

## 3. What this means for our Go2 tests

1. **Setup:** the Go2 rests on a stand with its feet off the ground, matching the fixed-base setups above. In MuJoCo the base is fixed at the same height.
2. **Signals:** steps and sines on one joint at a time, at a few amplitudes and frequencies, using the same kp and kd as the deployed policy. A short chirp makes it easier to see the delay and damping.
3. **Logged data:** joint positions, velocities, estimated torques and the commands, at the control rate, with timestamps, in the same format for sim and real.
4. **Metrics:** RMS position error, step rise time and overshoot, amplitude ratio and phase lag per sine frequency, the command-to-motion delay, and RMS torque error.
5. **First fixes to try:** MuJoCo has joint parameters for armature, damping and friction loss, so the PACE parameter set plus a command delay can be fitted directly in our simulator and compared before and after.

## References

1. J. Tan, T. Zhang, E. Coumans, A. Iscen, Y. Bai, D. Hafner, S. Bohez, V. Vanhoucke. [Sim-to-Real: Learning Agile Locomotion For Quadruped Robots](https://arxiv.org/abs/1804.10332). RSS 2018.
2. J. Hwangbo, J. Lee, A. Dosovitskiy, D. Bellicoso, V. Tsounis, V. Koltun, M. Hutter. [Learning agile and dynamic motor skills for legged robots](https://arxiv.org/abs/1901.08652). Science Robotics, 2019.
3. F. Bjelonic, F. Tischhauser, M. Hutter. [Towards bridging the gap: Systematic sim-to-real transfer for diverse legged robots](https://arxiv.org/abs/2509.06342) (PACE). arXiv, 2025.
4. N. Fey, G. B. Margolis, M. Peticco, P. Agrawal. [Bridging the Sim-to-Real Gap for Athletic Loco-Manipulation](https://arxiv.org/abs/2502.10894). arXiv, 2025.
5. Dao and Fern. [Simulator Adaptation for Sim-to-Real Learning of Legged Locomotion via Proprioceptive Distribution Matching](https://arxiv.org/abs/2604.11090). arXiv, 2026.
6. T. He et al. [ASAP: Aligning Simulation and Real-World Physics for Learning Agile Humanoid Whole-Body Skills](https://arxiv.org/abs/2502.01143). arXiv, 2025.
7. [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym), Unitree's training code (Go2 config: `legged_gym/envs/go2/go2_config.py`).
8. [rl_sar](https://github.com/fan-ziqi/rl_sar), the deployment framework (Go2 configs in `policy/go2/`).
9. [MuJoCo modeling documentation](https://mujoco.readthedocs.io/en/stable/modeling.html), for the joint `armature`, `damping` and `frictionloss` attributes.
