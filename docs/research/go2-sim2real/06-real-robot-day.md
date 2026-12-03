# 06 · Real robot day: step by step

> **Status:** plan for the first real-robot session, both parts. Results are added at the end of this page after the session.
> **Time needed:** about 2 hours with the robot: 20 min setup, 45 min Part A, 40 min Part B, 15 min copies and first analysis.
> **Laptop:** the one prepared in "Before the day". All commands run in `~/go2-sim2real` with `(.venv)` active unless a step says otherwise.

## Before the day

1. **Laptop ready:** `./setup/check_env.sh` shows `0 to fix` ([repository README](../../../README.md), "Setup on a new laptop").
2. **Rehearsed on that laptop:**
   - Part A: `cd joint_level && python sim_joint_test.py ~/go2-sim2real/unitree_mujoco/unitree_robots/go2/scene_fixed.xml --leg FR`, and once over DDS with Unitree's C++ simulator (`joint_level/README.md`, "Rehearsing the real-robot script").
   - Part B: one run B ([03 § 8](03-reproduction-guide.md#8-run-b-unitrees-simulator--the-real-robot-program-3-terminals-5-min)), pressing `9` and then `P` once at the end to see both stops work.
3. **Agreed with the mentors:**
   - the support for Part A (about 8 cm wide, at most 20 cm long, at least 40 cm tall, with a strap);
   - a 2-hour slot with nobody else's programs running on the robot (navigation, SLAM, the deployment team's tests);
   - the two rl_sar patches that change `rl_real_go2` (command cap, keyboard/stick), with the deployment team;
   - the robot is a Go2 **EDU** (low-level control works only on EDU).
4. **Bring:** the support and strap, Ethernet cable, a charged battery, floor tape and a tape measure, a phone on a tripod, a stopwatch, a USB stick for copies, the team's Go2 safety protocol and checklist.

## People

| Role | Does |
|---|---|
| **Operator** | at the laptop. Part A: finger on `Ctrl+C`. Part B: types the keys from the operator sheet |
| **Spotter** | watches the robot, calls "STOP", can reach the battery |
| **Supervising mentor** | present for the whole session |
| **Video** (Part B) | films the robot and the floor marks from the side, stopwatch in view |

Everyone else stays at least 2 m from Part A and 3 m from Part B. Before filming, tell everyone present; film the robot and the floor, not people.

## 0. Connect and listen (10 min)

1. Robot on the floor, power on. It stands up by itself.
2. Plug the Ethernet cable into the robot and the laptop. Switch the wired port to the robot's network: `nmcli con up go2` (the `go2` profile is made once before the day: `sudo nmcli con add type ethernet ifname <port> con-name go2 ipv4.method manual ipv4.addresses 192.168.123.99/24 connection.autoconnect no`).
3. Find the interface and check the network:
   ```bash
   ip a                                  # the interface with 192.168.123.99, e.g. enp3s0
   IFACE=enp3s0                          # use your name; set it again in every new terminal
   ./setup/check_env.sh $IFACE
   ```
   **Expect:** `robot answers at 192.168.123.161`.
4. Listen-only check (sends nothing):
   ```bash
   python behaviour_level/log_dds.py --iface $IFACE --out runs/$(date +%F)_real_listen/dds.csv
   ```
   **Expect:** `receiving rt/lowstate - logging` within a few seconds. Stop with `Ctrl+C` after 10 s.
   **If it fails:** `No rt/lowstate after 10 s` → wrong interface or address; check `ip a` and the cable.

## 1. Part A: joint tests (45 min)

Full procedure and safety rules: `joint_level/protocol.md`. Stop at any time: `Ctrl+C` (all motors go into damping), then the battery.

1. `cd joint_level && python joint_test.py --iface $IFACE --leg FR`
   - The robot lies down and the script switches off Unitree's controller. The legs go limp.
   - **If it says the motion switcher did not answer:** not an EDU, or the wrong interface. Nothing was sent; stop here.
2. Two people lift the robot onto the support, hands on the body, and strap it. Feet clear of the floor; swing each leg gently by hand to check it misses the support.
3. Everyone 2 m back. The operator presses Enter. The legs move to the home pose over 3 s, then the tests run for 70 s.
   - **After the move to the home pose, the first test moves only the front-right hip** (sideways). If any other joint moves then, `Ctrl+C` and report: the joint order is wrong.
4. Check FR before going on:
   ```bash
   python compare.py ../results/sim/joint_level/sim_all.csv.gz logs/real_FR_<time>.csv --out report_FR
   ```
   Open `report_FR/FR_hip.png`: the real line should follow the command like the simulation line, a little later. A flat line or wild oscillation → stop and ask the mentor.
5. Run FL, RR, RL (`--leg FL` etc.), then FR once more. The robot stays on the support; each run asks for Enter again.
6. Lift the robot off the support and lay it on the floor. **No restart:** Unitree's controller stays off, which is what Part B needs.

## 2. Part B: walking (40 min)

Full procedure: [operator sheet](../../../behaviour_level/L1_operator_sheet.md). Clear 3 m zone, floor marks every 0.5 m along the walking line. The robot lies on the floor before `rl_real_go2` starts.

**Stop ladder:** `Space` (stop walking) → `9` (lie down, then soft) → `P` (soft at once) → battery off. From the remote, independent of the laptop: `B` (lie down), `L1`+`X` (soft). Never touch the sticks or press `A`. `rl_real_go2` has no tilt protection: only people can stop a fall.

For each run (new name each time: `run1`, `run2`, `run3`):

1. **T2, logger:**
   ```bash
   RUN=$(date +%F)_real_L1_run1
   python behaviour_level/log_dds.py --iface $IFACE --out runs/$RUN/dds.csv
   ```
2. **T3, rl_sar:**
   ```bash
   cd ~/go2-sim2real/rl_sar && ./cmake_build/bin/rl_real_go2 $IFACE
   ```
   Wait for `The motion control-related service is deactivated` (immediate after Part A).
3. Click the T3 terminal. Press `0` and wait until the robot stands still. Start the video.
4. Press `1` and start the stopwatch at the same moment. Follow the operator sheet to 0:38.
5. At 0:38: `Space`, then `9`. The robot lies down and goes soft by itself.
6. `Ctrl+C` in T3, then in T2. Stop the video.
7. Save and analyse:
   ```bash
   ./behaviour_level/save_run.sh $RUN "real Go2, <floor type>, operator <name>"
   python behaviour_level/analyze_run.py runs/$RUN
   ```
   Check the alignment line in `metrics.md` (match error below about 0.02 rad). Write down the distance walked in each segment from the video.

## 3. End of the session (15 min)

1. Robot lying and soft: power it off at the battery. Next power-on it walks with Unitree's controller again.
2. Copy `runs/` and `joint_level/logs/` (with the videos) to two places, e.g. the USB stick and the team drive.
3. Fill in the results below the same day, while you still remember what you saw.

## Results

Session of **30 Nov 2026** (Part A filled in by Samandar Karimov, Part B by Marvarid Parmonova).

| Item | Value |
|---|---|
| Date, people present | 30 Nov 2026; Samandar Karimov (operator), Marvarid Parmonova, Asilbek Yallaboyev (supervising mentor) |
| Laptop, robot | Samandar's laptop, native Ubuntu 22.04, `enp55s0` at 192.168.123.99; `check_env.sh enp55s0`: 19 OK, 0 to fix. Go2 EDU, battery 3/4 at the start of Part A |
| Part A runs (18:45–18:57) | `results/real/joint_level/logs/real_FR_20261130_184554`, `real_FL_20261130_185111`, `real_RR_20261130_185252`, `real_RL_20261130_185451`, `real_FR_20261130_185637` (all full length, no stop) |
| Part B runs | all walks in **one** `rl_real_go2` session with **one** logger (41 min), split afterwards by time into `runs/2026-11-30_real_L1_s01` … `s10`; `s04` follows the L1 timetable exactly, `s03` too except the arc (yaw 0.4); both have long standing periods before and after |
| Anything unexpected | Part A: no narrow support was at hand, so the robot was hung from the G1 lifting frame by a hook in its back handle; the body swung during the tests (handled in the analysis). Part B: two runs (`s03`, `s04`) follow the 38 s script; the others (`s05`–`s10`) are 2 m speed trials timed with a stopwatch (forward/backward held until the 2 m mark); the robot stands lower once the policy starts (`1`), as in simulation; it curved while walking straight; FL and RR felt hot after the session and a slowly flashing red light (hardware abnormality) appeared at the end. Analysis: [05 § 3](05-sim-results-and-gap-report.md#3-real-robot-30-nov-2026) |

**Lessons for the next session:** start a new logger and a new `rl_real_go2` for every walking run and save it straight away; have a rigid narrow support ready for Part A.

Joint-level results are in [07](07-joint-level-report.md), behaviour-level results into [05 § 3](05-sim-results-and-gap-report.md#3-real-robot-30-nov-2026).
