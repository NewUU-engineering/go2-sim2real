# Go2 sim2real: measuring the gap of the deployed walking policy

> **Status (2 Dec 2026):** complete for both parts: literature review, protocols, tools, simulation baselines and the first real-robot session (30 Nov 2026). Behaviour-level real results: [05 § 3](05-sim-results-and-gap-report.md#3-real-robot-30-nov-2026); joint-level: [07](07-joint-level-report.md).
> **Team:** Marvarid Parmonova (Part B, behaviour level) · Samandar Karimov (Part A, joint level).
> **Task:** "Go2: research and measure the sim2real gap of the deployed walking policy" (NewUU robotics internship). It builds on the deployment task "Go2: deploy RL walking policies on the real robot with rl_sar".

## In one paragraph

We take the walking policy the deployment team runs on our Unitree Go2 (rl_sar's HIMLoco policy) and measure how differently it behaves in simulation and on the real robot. Each platform gets the same 38-second command script (forward, backward, turn left, turn right, arc, with stops between) and is logged in the same format. The same scripts turn the logs into a metrics table and plots.

So far, in simulation:
- the policy walks at about **¾ of the commanded speed**;
- it **barely turns on the spot**;
- **two different simulators agree within ~3 %**, which makes simulation a solid baseline for the real comparison.

We also found and fixed two bugs in the deployment program and two measurement pitfalls that would have faked a sim2real gap.

![Velocity tracking in simulation](assets/velocity_overlay_runB.png)

## Read in this order

| # | Document | For whom | What's inside |
|---|---|---|---|
| 01 | [Literature review](01-literature-review.md) | everyone | what causes the gap, how papers measure it (joint and behaviour level), how to reduce it; 31 references |
| 02 | [Experiment protocol](02-experiment-protocol.md) | reviewers, anyone comparing results | the test script, what is logged, exact metric definitions, comparison rule |
| 03 | [Reproduction guide](03-reproduction-guide.md) | anyone repeating the experiment | every command from an empty laptop to plots, each with why / expect / if it fails |
| 04 | [Troubleshooting](04-troubleshooting.md) | anyone stuck | 26 problems we met (symptom → cause → fix), plus anticipated real-robot risks |
| 05 | [Results and gap report](05-sim-results-and-gap-report.md) | mentors, reviewers | simulation and real-robot results (behaviour level), findings, gap-source analysis, recommendations |
| 06 | [Real robot day](06-real-robot-day.md) | the test team | step-by-step plan for the robot session, both parts; results added after |
| 07 | [Joint-level gap report (Part A)](07-joint-level-report.md) | mentors, reviewers | real-robot joint tests: how each motor follows commands vs simulation, where the gap comes from (hanging, latency, actuators), fitted joint model, recommendations |

**Short on time?** Read the summary of [05](05-sim-results-and-gap-report.md) and look at the plots in `assets/`.

## Where the code lives

In the combined team repository (`go2-sim2real`), these docs sit in `docs/`, our scripts in `behaviour_level/` and Part A's in `joint_level/`. Repository link: **`https://github.com/NewUU-engineering/go2-sim2real`**. If only the docs are pushed to the NewUU-engineering docs repo, the code lives in the team repository.

| File | Purpose |
|---|---|
| `log_dds.py` | listen-only DDS logger, same for simulator and real Go2 (`dds.csv`, 200 Hz) |
| `analyze_run.py` | one run → `metrics.md/json`, `segments.md`, plots; time alignment and joint-order mapping built in |
| `compare_runs.py` | several runs → side-by-side table and overlay plots |
| `save_run.sh` | copies rl_sar's log into a run folder with commit and policy checksum |
| `autopilot.py` | plays the test script with exact timing (simulation only) |
| `L1_operator_sheet.md` | the test script for a human operator |
| `patches/csv_logger_timestamps.patch` | rl_sar logger: timestamp + commands per row (from Sevinch Elmuradova) |
| `patches/command_limits.patch` | caps keyboard commands at ±0.3 m/s, ±0.5 rad/s |
| `patches/keyboard_when_sticks_idle.patch` | lets the keyboard drive `rl_real_go2` when the remote's sticks are idle |

## Task deliverables and status

| Deliverable (from the task) | Status | Where |
|---|---|---|
| Literature review in md, pushed to `research/` | ✅ both parts merged | [01](01-literature-review.md) |
| Test protocol: behaviour-level command script | ✅ | [02 § 3](02-experiment-protocol.md#3-behaviour-level-test-the-l1-command-script), `behaviour_level/L1_operator_sheet.md`, `behaviour_level/autopilot.py` |
| Test protocol: joint-level step/sine tests (robot on a support) | ✅ Part A | `joint_level/protocol.md`, summary in [02 § 5](02-experiment-protocol.md#5-joint-level-protocol-part-a) |
| Logging + analysis scripts, same format sim and real | ✅ (used on the real robot, 30 Nov) | `behaviour_level/`, [03 § 11](03-reproduction-guide.md#11-data-format-shared-by-sim-and-real) |
| Gap report: metrics table sim / real / difference + overlay plots | ✅ both parts, sim + real (joint-level overlays in `results/real/joint_level/`) | [05](05-sim-results-and-gap-report.md) |
| Where the gap comes from + recommendations | ✅ updated with the real findings ([05 § 3.4, § 6](05-sim-results-and-gap-report.md#34-interpretation-where-the-gap-comes-from)) | [05 § 5–6](05-sim-results-and-gap-report.md#5-where-a-gap-can-come-from) |

## Merging with Part A: checklist

To finish the joint report, we need from Part A:

- [x] Joint-level literature: merged into [01](01-literature-review.md) § 3.1 and § 4.1 (references 4, 7, 13, 14, 24, 30, 31).
- [x] Joint-level protocol: `joint_level/protocol.md`, summary in [02 § 5](02-experiment-protocol.md#5-joint-level-protocol-part-a).
- [x] Joint-test scripts in the team code repo: `joint_level/` (real robot `joint_test.py`, simulator baseline `sim_joint_test.py`).
- [x] Log format: each part keeps its own; the joint order is the same (`q_FR_hip` … = `q_0` …).
- [x] Simulation results and overlay plots of the joint tests (`results/sim/joint_level/`). Real ones after robot day, for the joint table in [05 § 3](05-sim-results-and-gap-report.md#3-real-robot-30-nov-2026).
- [x] Part A's analysis of actuator and latency contributions: [07](07-joint-level-report.md), "Where the gap comes from" (real robot, 30 Nov 2026).

## Acknowledgements

Sevinch Elmuradova and Ozodbek Azimurodov (rl_sar deployment) provided the logger patch, the policy and configuration checks, and observations from their own runs. Mentors: Mustafokulov Azimbek, Asilbek Yallaboyev.
