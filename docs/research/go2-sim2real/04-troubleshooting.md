# 04 · Troubleshooting: every problem we met and how we fixed it

This list comes from setting up and running the experiments on a Windows + WSL2 laptop, 24–28 Nov 2026. Each entry has the **symptom** (what you see), the **cause** (why it happens) and the **fix**. Entries marked ⭐ changed our results or our understanding of them, so they matter for anyone who measures sim2real gaps, not only for setup.

**How to use it:** search this page (Ctrl + F) for a word from your error message. If nothing matches, go to [§ When nothing here helps](#when-nothing-here-helps).

| Code | Area | Short name |
|---|---|---|
| [T-01](#t-01) | Setup | `wsl` or `code` not found |
| [T-02](#t-02) | Setup | apt package not found / lock |
| [T-03](#t-03) | Build | `build.sh` fails: ONNX Runtime 404 |
| [T-04](#t-04) | Build | compiler `Killed` (out of memory) |
| [T-05](#t-05) | Build | WSL restarted in the middle of a build |
| [T-06](#t-06) | Build | `scene.xml` missing in rl_sar_zoo |
| [T-07](#t-07) | Shell | a pasted path got glued to the previous command |
| [T-08](#t-08) | DDS | nothing connects: "no rt/lowstate", "not multicast-capable" |
| [T-09](#t-09) | Python | `Could not locate cyclonedds` |
| [T-10](#t-10) | Sim | MuJoCo window frozen, won't close |
| [T-11](#t-11) | Sim | robot rolls over before it stands up |
| [T-12](#t-12) ⭐ | rl_sar | holding a key → robot does acrobatics or flips |
| [T-13](#t-13) | Sim | "PAUSE" at the top of the MuJoCo window |
| [T-14](#t-14) ⭐ | rl_real_go2 | robot stands but never walks with the keyboard |
| [T-15](#t-15) | rl_real_go2 | stuck forever on "Try to deactivate" |
| [T-16](#t-16) | Autopilot | "rl_sar did not become ready" / policy started too early |
| [T-17](#t-17) | Saving | `save_run.sh` errors |
| [T-18](#t-18) ⭐ | Logging | robot seems to react seconds late; moves during "stop" |
| [T-19](#t-19) ⭐ | Analysis | left and right legs swapped in plots |
| [T-20](#t-20) | Timing | the sim pauses about 1 s before the test starts |
| [T-21](#t-21) | Laptop | simulation looks slow or jerky |
| [T-22](#t-22) | Crash | `Segmentation fault` |
| [T-23](#t-23) | Analysis | `tau_est` is all zeros in run A |
| [T-24](#t-24) ⭐ | Scene | default scene has steps in front of the robot |
| [T-25](#t-25) | Graphics | black window, no floor visible |
| [T-26](#t-26) ⭐ | Policy | turning on the spot barely works |

---

<a id="t-01"></a>
### T-01 · `wsl` or `code` not found
- **Symptom:** PowerShell says `wsl is not recognized`, or Ubuntu says `code: command not found`.
- **Cause:** WSL is not installed, or VS Code's WSL extension is missing.
- **Fix:** `wsl --install -d Ubuntu-24.04` in an administrator PowerShell, then reboot. For VS Code: install the **WSL** extension (Ctrl + Shift + X), then `><` (bottom-left) → *Connect to WSL* → *Open Folder*.
- **Also check:** if your prompt still starts with `PS C:\`, you are in Windows, not Ubuntu. Linux commands will not work there.

<a id="t-02"></a>
### T-02 · apt: `Unable to locate package` or `Could not get lock`
- **Cause:** a package name differs on your Ubuntu version, or another install is running.
- **Fix:** remove the missing package from the line and rerun (e.g. `liblcm-dev` is optional). For the lock, wait a minute and retry. Never delete lock files by hand.

<a id="t-03"></a>
### T-03 · `./build.sh -mj` fails: ONNX Runtime download returns 404
- **Symptom:** the build stops while downloading `onnxruntime-linux-x64-1.22.0`; the log shows `404 Not Found`.
- **Cause:** the download link inside rl_sar's script stopped working (Nov 2026). It is an upstream problem, not your machine.
- **Fix:** ONNX is only needed for `.onnx` policies; ours is a `.pt` file (LibTorch). Run the build steps by hand, skipping ONNX ([03 § 3.4](03-reproduction-guide.md#34-build-manual-steps-not-buildsh)). The harmless warning `ONNX Runtime not found` remains.
- **Does it change the policy?** No. The policy file and its md5 are untouched; only the build path differs.

<a id="t-04"></a>
### T-04 · Compiler `Killed signal terminated program cc1plus`
- **Cause:** out of memory. Each parallel compile job needs ~1–2 GB; WSL often sees only half of the laptop's RAM.
- **Fix:** `cmake --build cmake_build -j1`. Optionally give WSL more memory: create `C:\Users\<you>\.wslconfig` with
  ```ini
  [wsl2]
  memory=6GB
  ```
  then `wsl --shutdown` and reopen.

<a id="t-05"></a>
### T-05 · WSL or the laptop restarted in the middle of a build
- **Fix:** nothing is lost. `cd ~/go2-sim2real/rl_sar && cmake --build cmake_build -j2` continues where it stopped. Redo `sudo ip link set lo multicast on` afterwards ([T-08](#t-08)).

<a id="t-06"></a>
### T-06 · `scene.xml` (or `go2.xml`) not found when starting rl_sim_mujoco
- **Cause:** the robot descriptions (rl_sar_zoo) are a separate download.
- **Fix:** `cd ~/go2-sim2real/rl_sar && bash scripts/download_robot_descriptions.sh`, then redo the flat-scene step ([03 § 3.6](03-reproduction-guide.md#36-make-a-flat-floor-without-obstacles)).

<a id="t-07"></a>
### T-07 · A pasted path got glued to the previous command
- **Symptom:** strange errors like `cd: too many arguments`, or a command line that contains two commands.
- **Cause:** the terminal still had half-typed text when you pasted.
- **Fix:** press `Ctrl + C` to clear the line, then paste again. Paste one block at a time.

<a id="t-08"></a>
### T-08 · DDS: nothing connects
- **Symptoms:** the logger prints `No rt/lowstate after 10 s`; an error mentions `selected interface "lo" is not multicast-capable`; `rl_real_go2` never sees the simulated robot.
- **Cause (most common):** multicast is off on the loopback interface `lo`. It resets after every reboot or `wsl --shutdown`.
- **Fix:** `sudo ip link set lo multicast on` (check: `ip link show lo | head -1` contains `MULTICAST`).
- **Other causes, in order:**
  1. Different DDS domains: `rl_real_go2` is hard-coded to domain 0, unitree_mujoco defaults to 1 → start the sim with `-i 0`.
  2. Different interfaces: all three programs must use `lo` in simulation.
  3. Wrong start order: start T1 (sim) → T2 (logger) → T3 (rl_sar). If in doubt, close all three and restart in that order.

<a id="t-09"></a>
### T-09 · `pip install` fails with `Could not locate cyclonedds`
- **Cause:** the Python package `cyclonedds==0.10.2` needs the C library of the same version, and pip cannot find it.
- **Fix:** build CycloneDDS `releases/0.10.x` and set `CYCLONEDDS_HOME` ([03 § 5](03-reproduction-guide.md#5-python-tools-once-10-min)).
- **Python version:** works on 3.10 and 3.12; fails on 3.13. Check with `python3 --version`.

<a id="t-10"></a>
### T-10 · MuJoCo window frozen and won't close
- **Fix:** `Ctrl + C` in the terminal that started it. If that doesn't help, in any Ubuntu terminal: `pkill -9 -f rl_sim_mujoco` (or `pkill -9 -f unitree_mujoco`). If the terminal behaves strangely afterwards, type `reset` and press Enter.

<a id="t-11"></a>
### T-11 · The robot rolls over before it stands up (run A)
- **Cause:** rl_sim_mujoco starts the robot in the air with its legs limp; if you press `0` too late, it lands badly.
- **Fix:** in the terminal, `R` (reset) and immediately `0`. If you are too slow, use `Enter` (pause) → `R` → `0` → `Enter` (resume). Or use the autopilot, which does this for you. `0` cannot flip back a robot that is already on its back.

<a id="t-12"></a>
### T-12 ⭐ · Holding a key → the robot does acrobatics or flips
- **Symptom:** after holding `W` or `Q`, the terminal shows e.g. `x:0.70 yaw:3.10`, and the robot jumps, spins and falls.
- **Cause:** in rl_sar every key press adds ±0.1 to the command, with **no upper limit**. A held key auto-repeats about 30 times per second.
- **Fix:** apply `command_limits.patch` (caps at ±0.3 m/s and ±0.5 rad/s) and **tap** keys, never hold them.
- **Why it matters beyond simulation:** the same code drives the real Go2. One held key on robot day could command speeds the policy was never meant for. Agree the cap with the mentors and the deployment team before robot day.

<a id="t-13"></a>
### T-13 · "PAUSE" at the top of the MuJoCo window
- **Cause:** you pressed `Space` while the MuJoCo window had focus (MuJoCo's own pause key).
- **Fix:** click the MuJoCo window, press `Space` again, then click back into the terminal. All rl_sar keys belong in the **terminal**.

<a id="t-14"></a>
### T-14 ⭐ · `rl_real_go2`: the robot stands but never walks with the keyboard
- **Symptom (run B):** `0` makes the robot stand and `1` starts the policy, but `W`, `S`, `Q`, `E` have no effect. The terminal briefly shows `x:0.10`, then it goes back to 0.
- **Cause:** in `rl_real_go2.cpp`, `GetState()` copies the remote's stick positions into the walking commands **every control cycle**. With no remote connected (or sticks centred), that is 0, so every keyboard command is overwritten within 5 ms.
- **Fix:** `keyboard_when_sticks_idle.patch`. The sticks override the keyboard only while they are moved (dead band 0.05); when they are released, the commands go back to 0 once, so the robot stops.
- **Why it matters beyond simulation:** with the unpatched program, the real robot can only be driven with the analog sticks, so exact test commands (0.3 m/s, 0.5 rad/s) cannot be reproduced by thumb. This is probably why nobody noticed it during deployment: the deployment team drove with the remote.

<a id="t-15"></a>
### T-15 · `rl_real_go2` stuck forever on `Try to deactivate the motion control-related service`
- **In simulation:** `CheckMode failed ...` for about 10 s and then `... is deactivated` is **normal** (the simulator has no sport-mode service).
- **If it never ends:** the program found a real sport-mode service, i.e. a real robot on the network. Check that you started it with `lo`, not with an Ethernet interface name. Stop with `Ctrl + C`.

<a id="t-16"></a>
### T-16 · Autopilot: "rl_sar did not become ready" or the policy started too early
- **Cause 1:** rl_sar was still starting or loading the policy (slow laptop). The autopilot waits for a ready message and gives up after a timeout.
- **Fix 1:** run it again; close other heavy programs first.
- **Cause 2 (fixed in the current autopilot):** an early version pressed `1` when it saw `Pre Getting up completed` instead of `Getting up completed`, so the policy started mid-get-up. The current version matches the exact message and checks that `RL Controller` appears, retrying up to 3 times.
- **If the robot stood but did nothing for the whole test in run B:** that is [T-14](#t-14), not the autopilot.

<a id="t-17"></a>
### T-17 · `save_run.sh` errors
| Message | Cause | Fix |
|---|---|---|
| `motor.csv is missing or empty` | rl_sar built without the logger patch, or `1` was never pressed | apply the patch and rebuild; redo the run |
| `rl_sar.csv already exists` | the run name is taken | use the next number (`_run2`) |
| `analyze_run.py: no timestamp/command columns` | old rl_sar build without the logger patch | rebuild ([03 § 3.3–3.4](03-reproduction-guide.md#33-apply-the-three-patches-in-this-order)) |

<a id="t-18"></a>
### T-18 ⭐ · The robot seems to react seconds late and moves during "stop" segments
- **Symptom:** in run B's velocity plot, the measured speed lags the command by 1–3 s and the robot appears to walk while it should stand. Straight diagonal lines appear in the plot (missing data). See the example below.
- **What it looked like:** a 3-second "control delay". It was not real. rl_sar's own log of the same run showed the legs reacting immediately.
- **Cause:** a **logger backlog**. The Unitree Python SDK's subscriber queues every message and hands them to Python one at a time. When the laptop is busy (simulator + rl_sar + policy), the logger falls behind and stamps old messages with the current time. In one run the delay grew to 6.7 s, with 52 % repeated rows.
- **How we proved it:** the simulator's own clock (`tick` in each message) kept perfect time. We also reproduced the effect on another machine by starving the logger's Python: the old logger's worst delay was 2,064 ms and kept growing; the new one stayed at 18 ms.
- **Fix (two layers):**
  1. `log_dds.py` reads DDS directly with a *KeepLast(1)* buffer: it keeps only the newest message and drops stale ones inside DDS, so no queue can build up.
  2. `analyze_run.py` re-times every row with the robot's `tick`, then aligns the DDS log to rl_sar's log by matching the four thigh angles. It reports the shift and the match error, and refuses to align if the match is poor (`NOT aligned`).
- **Rule:** trust run B velocity numbers only when the analysis prints a match error below ~0.02 rad. Our runs 2 and 3 matched at 0.007 and 0.006 rad; run 1 (recorded with the old logger) at 0.021 rad.
- **Why it matters beyond simulation:** on the real robot the same laptop will run rl_sar, the policy and the logger. Without this fix, a logger artefact could be reported as a sim2real latency gap.

![Old logger: delayed, gappy velocity trace](assets/pitfall_old_logger_velocity.png)
*Old logger (run `2026-11-28_um_L1_run2_oldlogger`): the response lags the command, straight lines show missing data, and the robot appears to move during the stop after the forward segment. The run was repeated with the fixed logger.*

<a id="t-19"></a>
### T-19 ⭐ · Left and right legs swapped in the plots
- **Symptom:** a stumble seemed to be on the rear-right leg, but the video showed the rear-left.
- **Cause:** rl_sar logs joints in the **policy's order** (legs FL, FR, RL, RR), while Unitree messages use **FR, FL, RR, RL**. The mapping is `joint_mapping: [3,4,5,0,1,2,9,10,11,6,7,8]` in `policy/go2/himloco/config.yaml`. The first version of our analysis used Unitree names for rl_sar columns.
- **Fix:** the analysis now maps every column explicitly (`RLSAR_TO_UNITREE` in `analyze_run.py`). Metrics averaged over all joints (joint RMSE, torque RMS, power, stride frequency) were never affected; per-leg plots and legends were.
- **Lesson:** when two programs log the same robot, write the joint order of each one in the log documentation.

<a id="t-20"></a>
### T-20 · The simulator pauses about 1 s shortly before the test starts
- **Symptom (run B):** a constant offset of about 1.4–1.7 s between the DDS log and rl_sar's log, even with the new logger.
- **Cause:** the simulator freezes for about 1 s while `rl_real_go2` starts and loads the policy (the heaviest moment for the laptop), about 21 s before t = 0. During the 38 s test itself, the simulator kept real time (offset varied by ≤ 62 ms).
- **Effect on results:** none after alignment ([T-18](#t-18)); the shift is reported in `dds_time_base`.

<a id="t-21"></a>
### T-21 · The simulation looks slow or jerky compared with videos from other laptops
- **Cause:** WSL had 3.8 GB of RAM on our laptop. Three programs plus graphics compete for it. Native Ubuntu on a newer laptop looks smoother.
- **Does it change the results?** Not ours: during the tests the simulator kept real time (see [T-20](#t-20)) and both simulators gave the same metrics within ~3 %. Check yours: `analyze_run.py` reports the time base; large or growing offsets mean the machine is too slow.
- **Fix:** close the browser and other heavy programs; give WSL more memory ([T-04](#t-04)); use `-j1` builds.

<a id="t-22"></a>
### T-22 · `Segmentation fault` in rl_sar
- **Get a backtrace** (method from the deployment team):
  ```bash
  gdb ./cmake_build/bin/rl_sim_mujoco
  (gdb) run go2 scene_flat
  # press 0, then 1 in the terminal; after the crash:
  (gdb) bt
  (gdb) quit
  ```
- Send the `bt` output with your issue. Software rendering sometimes helps on WSL: `LIBGL_ALWAYS_SOFTWARE=1 ./cmake_build/bin/rl_sim_mujoco go2 scene_flat`.

<a id="t-23"></a>
### T-23 · `tau_est` is all zeros in run A
- **Cause:** rl_sim_mujoco never fills the estimated-torque field.
- **Fix:** none needed. `analyze_run.py` detects it and uses `tau_cal` (the PD torque computed by rl_sar) instead, and says so in `metrics.md` (`torque_source`). **Consequence:** run A torque numbers are computed torques, run B numbers are simulator joint torques (as the real robot will report). That is why run B's peak torque (26–29 N·m) is higher than run A's (21–22 N·m) without any change in behaviour.

<a id="t-24"></a>
### T-24 ⭐ · The default scene has bars and steps in front of the robot
- **Symptom:** strange stumbles or climbing at the end of a forward segment.
- **Cause:** rl_sar's `scene.xml` contains low bars at about 1.2 m and 1.6 m and steps from about 2.3 m.
- **Fix:** use `scene_flat.xml` (all `type="box"` lines removed) in **both** simulators ([03 § 3.6](03-reproduction-guide.md#36-make-a-flat-floor-without-obstacles)).

<a id="t-25"></a>
### T-25 · Black MuJoCo window or no floor visible (WSL graphics)
- **Fix:** in PowerShell, `wsl --shutdown`, wait 10 s, reopen Ubuntu, redo `sudo ip link set lo multicast on`. A missing floor is a drawing problem only; the robot still stands on the physical floor.

<a id="t-26"></a>
### T-26 ⭐ · Turning on the spot barely works
- **Symptom:** after `Q × 5` (0.5 rad/s) the robot hardly rotates (≈ 0.02 rad/s); `E × 5` starts turning, then fades.
- **Not a setup bug.** It happens in both simulators, in our earlier Python test harness and, according to the deployment team, in their runs too ("it turns, but slowly"). Turning while walking (arc) works partly, and sideways walking (`A`/`D`) works well. It is a property of this policy checkpoint and is one of the main findings ([05 § 4](05-sim-results-and-gap-report.md#4-findings)).

---

## Anticipated problems on the real robot (not yet seen)

These come from the design of the setup. Check them on robot day; see the team's Go2 safety protocol for the full checklist.

| Risk | Why it can happen | Prevention |
|---|---|---|
| `rl_real_go2` and Unitree's sport mode fight over the legs | rl_sar switches sport mode off at start; if that fails, two controllers command the motors | wait for `... is deactivated` before pressing `0`; never run the navigation stack at the same time |
| The robot drops when `rl_real_go2` starts | `rl_real_go2` switches sport mode off (`ReleaseMode`) without lying the robot down first; the joint torques drop for a moment and the legs go slack | start it only with the robot lying on the floor, e.g. straight after Part A (sport mode already off); Unitree's own example calls `StandDown` before `ReleaseMode` |
| Laptop keyboard focus lost | keys go to whichever window is active; a click on the MuJoCo or file window means `Space`/`9`/`P` do nothing | keep the `rl_real_go2` terminal in front; the remote's `B` (lie down) and `L1`+`X` (soft) work regardless |
| Logger on the wrong interface | the robot is on the Ethernet interface (e.g. `enp3s0`), not `lo` | `ip a` to find the interface on `192.168.123.x`; pass it to both `rl_real_go2` and `log_dds.py` |
| No body velocity in the real logs | `rt/sportmodestate` stops when sport mode is off | yaw rate from the IMU gyro; forward speed from tape marks + video (or LiDAR odometry if available) |
| Command spikes from a held key | see [T-12](#t-12) | command cap patch + operator taps keys |
| Remote sticks touched by accident | they override the keyboard (by design of the stick patch) | the operator holds the remote but does not touch the sticks; `Space` on the laptop plus the e-stop method from the safety protocol ready |
| Laptop too slow → logger lag | see [T-18](#t-18) | new logger; close other programs; check the alignment line after every run |

## When nothing here helps

1. **Stop and save evidence first:** copy the full terminal output and note the step number of the guide.
2. **Check the basics:** right folder (`pwd`), venv active (`(.venv)`), multicast on, the three DDS programs started in order, rl_sar commit (`git log --oneline -3`) and policy md5.
3. **Isolate:** does run A work? Then the problem is in the DDS path (run B). Does the logger hear the sim without rl_sar? Then the problem is in rl_sar.
4. **Severe problems** (crashes that persist, a robot that moves unexpectedly, anything near real hardware): stop all programs, do not retry blindly, and ask a mentor. On the real robot, follow the e-stop procedure in the safety protocol first and debug later.
5. **Fixed something new?** Add it to this page with the same format (symptom, cause, fix).
