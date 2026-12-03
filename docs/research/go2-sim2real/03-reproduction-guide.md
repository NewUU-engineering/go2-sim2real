# 03 · Reproduction guide: run the Go2 sim2real experiments yourself

> **Status:** simulation part complete and tested (26–28 Nov 2026) on WSL2 Ubuntu 24.04. The real-robot steps are in [06-real-robot-day.md](06-real-robot-day.md).
> **Time needed:** about 2 hours for the first setup and 5 minutes per test run after that.
> **If something breaks:** every step has an "If it fails" line. The full list of problems we met and how we fixed them is in [04-troubleshooting.md](04-troubleshooting.md).

## How to read this guide

Do the steps in order. Each step has the same four parts:

- **Do:** the commands to copy and paste.
- **Why:** what the step is for, so you can adapt it if your machine is different.
- **Expect:** what you should see when it worked.
- **If it fails:** the quick fix. The troubleshooting codes such as [T-07](04-troubleshooting.md#t-07) point to the long explanation in [04-troubleshooting.md](04-troubleshooting.md).

Commands in `bash` blocks run in an Ubuntu terminal. Commands in `powershell` blocks run in Windows PowerShell.

---

## 0. What you are about to build

We run one fixed walking policy in two simulators. We give it the same 38-second command script every time, record everything in the same format, and compare the results.

```
                    ┌────────────────────────────── Run A ──────────────────────────────┐
                    │  rl_sim_mujoco  (rl_sar's own simulator: policy + MuJoCo in one   │
   keyboard keys ──►│  process, PD torque recomputed at 200 Hz)  ──► motor.csv (50 Hz)  │
   (autopilot or    └───────────────────────────────────────────────────────────────────┘
    human operator)
                    ┌────────────────────────────── Run B ──────────────────────────────┐
                    │  rl_real_go2 lo  ◄── DDS rt/lowstate ───  unitree_mujoco           │
                    │  (the REAL-robot   ─── DDS rt/lowcmd ───►  (Unitree's C++ sim,     │
                    │   program)                                 PD at 1 kHz)            │
                    │        │                                        │                  │
                    │        ▼                                        ▼                  │
                    │   motor.csv (50 Hz)                 log_dds.py (listen-only,       │
                    │                                     200 Hz) ──► dds.csv            │
                    └───────────────────────────────────────────────────────────────────┘
                                              │
                         save_run.sh ──► analyze_run.py ──► compare_runs.py
                                     (metrics.md, segments.md, plots/)
```

**Why two simulators?**
- **Run B** uses the exact program, communication layer (DDS) and logger that will be used on the real Go2. It is a dress rehearsal for robot day, and its logs have the same format as the real logs.
- **Run A** is the quickest way to check the policy works.
- Both load the same robot model file (verified identical, step 9). Any difference between A and B therefore comes from the software path (timing, PD update rate), not from physics.

### Exact versions we used

| Item | Version / identifier |
|---|---|
| OS | Windows 11 + WSL2, Ubuntu 24.04, Python 3.12 (Ubuntu 22.04 + Python 3.10 also tested for the Python tools) |
| Laptop | 8 cores, 3.8 GB RAM visible to WSL (works, but see [T-21](04-troubleshooting.md#t-21)) |
| rl_sar | [fan-ziqi/rl_sar](https://github.com/fan-ziqi/rl_sar) commit `376d42c` + our 3 patches (step 3) |
| Policy | `policy/go2/himloco/himloco.pt`, md5 `80875bb1713e4d6bcd179da5d1842251` |
| Policy config | `policy/go2/himloco/config.yaml` + `policy/go2/base.yaml` (Kp 40, Kd 1, 50 Hz policy, physics dt 5 ms) |
| unitree_mujoco | [unitreerobotics/unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco), C++ simulator, MuJoCo 3.3.6 |
| unitree_sdk2 / unitree_sdk2_python | latest `main` at the time (Nov 2026). **Record your commit with `git log -1` in each folder.** |
| CycloneDDS (Python) | `cyclonedds==0.10.2`, built against CycloneDDS `releases/0.10.x` |
| Our scripts | `behaviour_level/` in the team code repository (see [README](README.md#where-the-code-lives)) |

---

## 1. Workspace (once)

### 1.1 Windows only: get into Ubuntu

**Do** (PowerShell):
```powershell
wsl
```
**Why:** all tools are Linux tools. WSL2 runs Ubuntu inside Windows. On a native Ubuntu machine, skip this step.
**Expect:** the prompt changes from `PS C:\...>` to `user@machine:~$`.
**If it fails:** `wsl` not found → install WSL: run `wsl --install -d Ubuntu-24.04` in an administrator PowerShell, then reboot.

### 1.2 Create the folder and open it in VS Code

**Do:**
```bash
git clone https://github.com/NewUU-engineering/go2-sim2real ~/go2-sim2real
mkdir -p ~/go2-sim2real/{runs,comparisons}
cd ~/go2-sim2real
code .
```
**Why:** the team repository **is** the workspace: it already holds `behaviour_level/` (our scripts + patches), `joint_level/` (Part A's scripts) and these docs. Everything else (rl_sar, the simulator, the Python environment, your runs) is added inside it and ignored by git (`.gitignore`). It must live at exactly `~/go2-sim2real`, because `save_run.sh` and `autopilot.py` use that path. One folder holds everything. VS Code is optional, but run B needs three terminals at once and VS Code shows them side by side (terminal panel → split icon).
**Expect:** a VS Code window whose bottom-left corner says **WSL: Ubuntu**.
**If it fails:** `code: command not found` → open VS Code in Windows → click `><` (bottom-left) → *Connect to WSL* → *File → Open Folder* → `~/go2-sim2real`.

Final layout after all steps:
```
~/go2-sim2real/
├── behaviour_level/     our scripts + patches (in the repo)
├── joint_level/         Part A's joint tests (in the repo)
├── docs/ results/ setup/  (in the repo)
├── rl_sar/              rl_sar at 376d42c + our 3 patches, branch csv-logger
├── unitree_sdk2/        Unitree C++ SDK (installed to /opt/unitree_robotics)
├── unitree_mujoco/      Unitree's C++ simulator
├── unitree_sdk2_python/ Unitree Python SDK (used by the logger)
├── cyclonedds/          only if step 5 needed it
├── .venv/               Python environment
├── runs/                one folder per test run
└── comparisons/         side-by-side results
```

---

## 2. System packages (once, ~5 min)

**Do:**
```bash
sudo apt update
sudo apt install -y git cmake g++ build-essential wget iproute2 \
  libyaml-cpp-dev libeigen3-dev libboost-all-dev libspdlog-dev libfmt-dev libtbb-dev liblcm-dev \
  libglfw3-dev python3-venv python3-dev
```
**Why:** compilers and libraries for rl_sar, unitree_mujoco and the Python tools.
**Expect:** ends without lines starting with `E:`. It asks for your Ubuntu password; the typing is invisible, which is normal.
**If it fails:** `Unable to locate package liblcm-dev` → run it again without `liblcm-dev`. `Could not get lock` → another install is running; wait a minute and retry.

---

## 3. rl_sar with our three patches (once, 15–30 min)

### 3.1 Check our scripts are there

**Do:**
```bash
cd ~/go2-sim2real
chmod +x behaviour_level/save_run.sh setup/check_env.sh
ls behaviour_level behaviour_level/patches joint_level
```
**Why:** `behaviour_level/` holds the logger, the analysis scripts, the autopilot and the three rl_sar patches; `joint_level/` holds Part A's joint tests. Both came with the clone in step 1.2.
**Expect:** `log_dds.py analyze_run.py compare_runs.py save_run.sh autopilot.py L1_operator_sheet.md`, three `.patch` files, and Part A's `joint_test.py` etc.

### 3.2 Clone rl_sar at the agreed commit

**Do:**
```bash
cd ~/go2-sim2real
git clone --recursive https://github.com/fan-ziqi/rl_sar.git
cd rl_sar
git switch -c csv-logger 376d42c
git submodule update --init --recursive
git log --oneline -1
```
**Why:** everyone in the team (deployment and sim2real) uses the same commit, so results are comparable. The branch `csv-logger` keeps our changes apart from the original code.
**Expect:** `376d42c feat: add explicit default commands`.
**If it fails:** `fatal: unable to access` → network or VPN issue; retry. Submodule errors → run the last-but-one line again.

### 3.3 Apply the three patches, in this order

**Do:**
```bash
cd ~/go2-sim2real/rl_sar
for p in csv_logger_timestamps command_limits keyboard_when_sticks_idle; do
  git apply --check ../behaviour_level/patches/$p.patch && \
  git apply ../behaviour_level/patches/$p.patch && \
  git -c user.name="$USER" -c user.email="$USER@localhost" commit -qam "$p" && echo "applied $p"
done
git diff 376d42c --stat
```
**Why:** each patch fixes one thing we needed.

| Patch | What it changes | Why we need it |
|---|---|---|
| `csv_logger_timestamps` (from Sevinch Elmuradova, deployment team) | Turns on rl_sar's CSV logger and adds `timestamp_ms, cmd_x, cmd_y, cmd_yaw` to every row | Without the commands in the log we cannot compute tracking errors; the timestamp lets us line rl_sar's log up with the DDS log |
| `command_limits` | Caps commands at ±0.3 m/s (x, y) and ±0.5 rad/s (yaw) | Without it, each key press adds 0.1 with **no upper limit**; holding a key reached 0.7 m/s and 3.1 rad/s and the simulated robot flipped ([T-12](04-troubleshooting.md#t-12)) |
| `keyboard_when_sticks_idle` | In `rl_real_go2`, the remote's sticks override the keyboard only while they are moved | Without it, `rl_real_go2` copies the stick positions into the commands every 5 ms, so with no remote (or centered sticks) every keyboard command is reset to 0 and the robot stands but never walks ([T-14](04-troubleshooting.md#t-14)) |

**Expect:** `applied ...` three times, then `4 files changed, 34 insertions(+), 3 deletions(-)`. We tested that the three patches apply cleanly to `376d42c` in this order.
**If it fails:** `patch does not apply` → you are not on `376d42c`; redo 3.2.

> ⚠️ **The last two patches change the program that drives the real robot.** They are needed for keyboard-driven tests, but agree them with the mentors and the deployment team before using them on hardware.

### 3.4 Build (manual steps, not `build.sh`)

**Do:**
```bash
cd ~/go2-sim2real/rl_sar
bash scripts/download_inference_runtime.sh libtorch
bash scripts/download_robot_descriptions.sh
bash scripts/download_mujoco.sh
cmake src/rl_sar/ -B cmake_build -DUSE_CMAKE=ON -DUSE_MUJOCO=ON
cmake --build cmake_build -j2
ls cmake_build/bin
```
**Why:** these are the steps `./build.sh -mj` runs, minus the ONNX Runtime download, which was broken in Nov 2026 (HTTP 404, [T-03](04-troubleshooting.md#t-03)). Our policy is a `.pt` file, which runs on LibTorch, so ONNX is not needed.
**Expect:** a yellow `CMake Warning: ONNX Runtime not found` (harmless), then `ls` lists `rl_sim_mujoco` and `rl_real_go2`.
**If it fails:**
- `c++: fatal error: Killed signal terminated program cc1plus` → out of memory; use `-j1` ([T-04](04-troubleshooting.md#t-04)).
- `Could NOT find yaml-cpp` (or spdlog, Boost) → redo step 2.
- Download timeout → rerun that one download line.
- The laptop or WSL restarted mid-build → just run `cmake --build cmake_build -j2` again; it continues where it stopped ([T-05](04-troubleshooting.md#t-05)).

### 3.5 Check the policy file is the agreed one

**Do:**
```bash
md5sum ~/go2-sim2real/rl_sar/policy/go2/himloco/himloco.pt
```
**Why:** an md5 sum is a fingerprint of a file. Same fingerprint means the same network weights as the deployment team's.
**Expect:** `80875bb1713e4d6bcd179da5d1842251`.
**If it differs:** stop. Find out which policy the deployment team uses before measuring anything.

### 3.6 Make a flat floor without obstacles

**Do:**
```bash
cd ~/go2-sim2real
M=rl_sar/src/rl_sar_zoo/go2_description/mjcf
sed '/type="box"/d' $M/scene.xml > $M/scene_flat.xml
grep -c 'type="box"' $M/scene_flat.xml
```
**Why:** the default `scene.xml` has low bars and steps 1.2–3.4 m in front of the robot. The test walks forward and could reach them, which would spoil a flat-ground measurement. `scene_flat.xml` is the same file minus the box obstacles. The same file is copied into unitree_mujoco in step 4.3, so both simulators see the same floor.
**Expect:** `0`.

---

## 4. Unitree's simulator (once, ~20 min)

### 4.1 Unitree C++ SDK

**Do:**
```bash
cd ~/go2-sim2real
git clone https://github.com/unitreerobotics/unitree_sdk2.git
cd unitree_sdk2 && mkdir -p build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics -DBUILD_EXAMPLES=OFF
sudo make install -j2
```
**Why:** unitree_mujoco is built on it and looks for it in `/opt/unitree_robotics`. `-DBUILD_EXAMPLES=OFF` skips Unitree's demo programs: on Ubuntu 22.04 one of them (`h2x_dual_arm_example`) fails to link against the older yaml-cpp, which stops the install (tested 29 Nov 2026). If a build already failed: `cd .. && sudo rm -rf build` and repeat.
**Expect:** many `-- Installing:` lines.

### 4.2 MuJoCo 3.3.6

**Do:**
```bash
mkdir -p ~/.mujoco && cd ~/.mujoco
wget https://github.com/google-deepmind/mujoco/releases/download/3.3.6/mujoco-3.3.6-linux-x86_64.tar.gz
tar -xzf mujoco-3.3.6-linux-x86_64.tar.gz
ls ~/.mujoco
```
**Why:** the version unitree_mujoco's README asks for. rl_sar downloads its own MuJoCo (3.2.7) into its own folder; the two do not interfere.
**Expect:** a folder `mujoco-3.3.6`.

### 4.3 Build unitree_mujoco and give it the flat scene

**Do:**
```bash
cd ~/go2-sim2real
git clone https://github.com/unitreerobotics/unitree_mujoco.git
cd unitree_mujoco/simulate
ln -sfn ~/.mujoco/mujoco-3.3.6 mujoco
mkdir -p build && cd build
cmake .. && make -j2
cp ~/go2-sim2real/rl_sar/src/rl_sar_zoo/go2_description/mjcf/scene_flat.xml ~/go2-sim2real/unitree_mujoco/unitree_robots/go2/
ls unitree_mujoco
```
**Expect:** `unitree_mujoco`.
**If it fails:** `Could not find unitree_sdk2` → redo 4.1. `mujoco/include ... not found` → the `ln` line points to a wrong folder; check `ls ~/.mujoco`.

### 4.4 Allow DDS on the loopback interface (EVERY session)

**Do:**
```bash
sudo ip link set lo multicast on
ip link show lo | head -1
```
**Why:** DDS programs find each other with multicast messages. On Linux the loopback interface `lo` has multicast switched off by default, so nothing connects ([T-08](04-troubleshooting.md#t-08)).
**Expect:** the line contains `MULTICAST`.
**Remember:** this resets after every reboot and every `wsl --shutdown`.

---

## 5. Python tools (once, ~10 min)

**Do:**
```bash
cd ~/go2-sim2real
python3 --version
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install mujoco numpy pandas matplotlib tabulate
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
pip install -e unitree_sdk2_python
python -c "import unitree_sdk2py, pandas, matplotlib; print('python tools OK')"
```
**Why:** the DDS logger uses Unitree's Python SDK; the analysis uses pandas and matplotlib. The virtual environment `.venv` keeps these packages separate from the system Python.
**Expect:** Python 3.10 or 3.12, then `python tools OK`.
**If it fails with `Could not locate cyclonedds`** (common, [T-09](04-troubleshooting.md#t-09)), build CycloneDDS once, then install again:
```bash
cd ~/go2-sim2real
git clone -b releases/0.10.x https://github.com/eclipse-cyclonedds/cyclonedds
cd cyclonedds && mkdir -p build install && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=../install -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF
cmake --build . --target install -j2
echo 'export CYCLONEDDS_HOME=$HOME/go2-sim2real/cyclonedds/install' >> ~/.bashrc
export CYCLONEDDS_HOME=$HOME/go2-sim2real/cyclonedds/install
cd ~/go2-sim2real && source .venv/bin/activate
pip install cyclonedds==0.10.2 && pip install -e unitree_sdk2_python
```
Tested on Python 3.10 and 3.12. **Python 3.13 does not work** with `cyclonedds==0.10.2`.

**Golden rule for every Python command below:** the prompt must start with `(.venv)`. If it doesn't, run `cd ~/go2-sim2real && source .venv/bin/activate`.

---

## 6. The test: L1 command script

Every run, in both simulators and later on the robot, follows the same 38-second timetable. Time t = 0 is the moment the policy starts (key `1`).

| t (s) | Keys | Command after the keys | Segment |
|---|---|---|---|
| 0 | `1` | policy on, all commands 0 | stop |
| 3 | `W W W` | vx = 0.3 m/s | forward |
| 7 | `Space` | all 0 | stop |
| 10 | `S S S` | vx = −0.3 m/s | backward |
| 14 | `Space` | all 0 | stop |
| 17 | `Q` × 5 | yaw = +0.5 rad/s | turn left on the spot |
| 21 | `Space` | all 0 | stop |
| 24 | `E` × 5 | yaw = −0.5 rad/s | turn right on the spot |
| 28 | `Space` | all 0 | stop |
| 31 | `W W Q Q Q` | vx = 0.2 m/s, yaw = +0.3 rad/s | arc |
| 35 | `Space` | all 0 | stop |
| 38 | | end | |

Key reference for rl_sar (keys go into the **terminal**, not the MuJoCo window):

| Key | Effect |
|---|---|
| `0` | stand up (from lying) |
| `1` | start the walking policy |
| `W` / `S` | forward speed +0.1 / −0.1 m/s per press |
| `A` / `D` | sideways speed +0.1 (left) / −0.1 (right) m/s per press (not used in L1) |
| `Q` / `E` | turn rate +0.1 (left) / −0.1 (right) rad/s per press |
| `Space` | all commands back to 0 (use as the emergency stop) |
| `R` | reset the simulation (rl_sim_mujoco only) |
| `Enter` | pause / resume the simulation (rl_sim_mujoco only) |

**Two ways to play the timetable:**
- **Autopilot (recommended in simulation).** `behaviour_level/autopilot.py` starts rl_sar in a pseudo-terminal and types the keys at the exact times (±0.15 s). Runs are then directly comparable.
- **Human operator.** Read the keys from `behaviour_level/L1_operator_sheet.md` with a stopwatch (or a phone call timer). This is how the real robot will be driven. A manual run we did was within 2–4 % of the autopilot runs on every metric, so a human operator is good enough.

**Tap keys, never hold them.** A held key auto-repeats; without the command cap this flips the robot ([T-12](04-troubleshooting.md#t-12)).

---

## 7. Run A: rl_sar's own simulator (1 terminal, ~3 min)

### 7.1 With the autopilot

**Do:**
```bash
cd ~/go2-sim2real
python3 behaviour_level/autopilot.py rlsim --dry-run     # prints the timetable only
python3 behaviour_level/autopilot.py rlsim
```
**Why:** the autopilot starts `rl_sim_mujoco go2 scene_flat`, presses `R` and `0`, waits for `Getting up completed`, presses `1` (t = 0), checks that `RL Controller` appears, plays the timetable and closes rl_sar at 38 s.
**Expect:** a MuJoCo window; yellow `[autopilot]` lines in the terminal; the robot stands, walks forward, stops, walks backward, barely turns on the spot, walks an arc and stops; then `[autopilot] t = 38 s - test finished`.
**While it runs:** `Space` = emergency stop (all commands 0). `Ctrl + C` = abort (sends Space and closes rl_sar); use a new run name afterwards.
**If it fails:** `rl_sar did not become ready` → see [T-16](04-troubleshooting.md#t-16). The robot rolls over before standing → [T-11](04-troubleshooting.md#t-11).

### 7.2 By hand

**Do:**
```bash
cd ~/go2-sim2real/rl_sar
./cmake_build/bin/rl_sim_mujoco go2 scene_flat
```
1. Click the **terminal**. Press `R` and right away `0`. If the robot tips over first, use the slower order `Enter` (pause) → `R` → `0` → `Enter` (resume).
2. When it stands still, press `1` and start the stopwatch.
3. Follow the timetable in section 6. Check the line `x: y: yaw:` in the terminal: after `W W W` it must say `x:0.30`.
4. At 38 s press `Space`, then `Ctrl + C`.

### 7.3 Save and analyse (both ways)

**Do** (a terminal with `(.venv)`):
```bash
cd ~/go2-sim2real && source .venv/bin/activate
./behaviour_level/save_run.sh 2026-11-26_rlsim_L1_run1 "rl_sar sim, scene_flat, cap on, autopilot"
python behaviour_level/analyze_run.py runs/2026-11-26_rlsim_L1_run1
```
**Why:** rl_sar overwrites `policy/go2/motor.csv` every time it starts. `save_run.sh` copies it into `runs/<name>/rl_sar.csv` and writes `notes.md` with the date, rl_sar commit and policy md5. `analyze_run.py` writes `metrics.md`, `metrics.json` and the `plots/` folder.
**Expect:** a metrics table: joint tracking RMSE ≈ 0.135 rad, mechanical power ≈ 13–14 W, stride frequency ≈ 0.85–0.98 Hz.
**Note:** run A has **no body-velocity data** (rl_sim_mujoco does not publish it), so velocity tracking comes from run B only.
**Naming rule:** `<date>_<sim>_<script>_<runN>`, with sim = `rlsim` or `um`. `save_run.sh` refuses to overwrite an existing run; pick the next number.

---

## 8. Run B: Unitree's simulator + the real-robot program (3 terminals, ~5 min)

Open three terminals: **T1 sim**, **T2 logger**, **T3 rl_sar**. Start them in this order.

### 8.1 T1: the simulator
```bash
sudo ip link set lo multicast on
cd ~/go2-sim2real/unitree_mujoco/simulate/build
./unitree_mujoco -r go2 -s scene_flat.xml -i 0 -n lo
```
**Why `-i 0 -n lo`:** `rl_real_go2` always uses DDS **domain 0** (hard-coded), while unitree_mujoco defaults to domain 1. `lo` keeps all traffic inside the computer, so nothing can reach a real robot.
**Expect:** a MuJoCo window; the Go2 drops and lies on the floor.

### 8.2 T2: the logger (listen-only)
```bash
cd ~/go2-sim2real && source .venv/bin/activate
python behaviour_level/log_dds.py --iface lo --domain 0 --out runs/2026-11-28_um_L1_run1/dds.csv
```
**Why:** `log_dds.py` only reads `rt/lowstate` (joints, torques, IMU, foot forces, tick) and `rt/sportmodestate` (body position and velocity; simulator only) and writes one row per 5 ms. It never sends anything, so it is safe to use on the real robot too.
**Expect:** `receiving rt/lowstate - logging`, then a progress line every 5 s.
**If it fails:** `No rt/lowstate after 10 s` → [T-08](04-troubleshooting.md#t-08). `refusing to overwrite` → new run name.

### 8.3 T3: the real-robot program, pointed at the simulator
```bash
cd ~/go2-sim2real
python3 behaviour_level/autopilot.py um
```
**Why:** the autopilot starts `rl_real_go2 lo`, waits for it to give up looking for the robot's sport-mode service, then presses `0`, `1` and the timetable. By hand, run `./rl_sar/cmake_build/bin/rl_real_go2 lo` and type the keys yourself.
**Expect:** for about 10 s, `CheckMode failed. Error code: ...` lines, then `The motion control-related service is deactivated`. **That is normal in simulation:** on the real robot, this is where rl_sar switches off Unitree's sport mode; the simulator has none, so it times out and carries on. Then the robot stands and follows the timetable.
**If it fails:** the robot stands but never walks → the stick patch is missing ([T-14](04-troubleshooting.md#t-14)). Stuck forever on `Try to deactivate` → something real is on the network; check you used `lo` ([T-15](04-troubleshooting.md#t-15)).

### 8.4 Stop, save, analyse

**Stop in this order:** T3 (autopilot closes itself at 38 s, or `Ctrl + C`) → T2 `Ctrl + C` → T1 close the window or `Ctrl + C`.
Then in T2:
```bash
./behaviour_level/save_run.sh 2026-11-28_um_L1_run1 "unitree_mujoco + rl_real_go2 lo, autopilot"
python behaviour_level/analyze_run.py runs/2026-11-28_um_L1_run1
```
**Expect:** besides the run A metrics, now also `vx_tracking_rmse_mps` (≈ 0.05), `yaw_rate_tracking_rmse_radps` (≈ 0.22), falls, max roll/pitch, a `dds_time_base` line and `segments.md` (commanded vs measured speed per segment).
**Check the alignment line.** `dds_time_base` should end with `aligned to rl_sar joints: shifted +X s (match error 0.00Y rad)` with a match error below about 0.02 rad. If it says `NOT aligned`, do not trust the velocity numbers of that run ([T-18](04-troubleshooting.md#t-18)).

---

## 9. Compare runs

### 9.1 Prove both simulators use the same robot model
```bash
cd ~/go2-sim2real
diff rl_sar/src/rl_sar_zoo/go2_description/mjcf/go2.xml unitree_mujoco/unitree_robots/go2/go2.xml && echo "go2.xml IDENTICAL"
diff rl_sar/src/rl_sar_zoo/go2_description/mjcf/scene_flat.xml unitree_mujoco/unitree_robots/go2/scene_flat.xml && echo "scene_flat.xml IDENTICAL"
```
**Expect:** both `IDENTICAL` lines. Quote this output in your report.

### 9.2 Side-by-side table and overlay plots
```bash
python behaviour_level/compare_runs.py runs/2026-11-26_rlsim_L1_run1 runs/2026-11-26_rlsim_L1_run3 \
  runs/2026-11-28_um_L1_run1 runs/2026-11-28_um_L1_run2 runs/2026-11-28_um_L1_run3 \
  --out comparisons/2026-11-28_runA_vs_runB
```
**Expect:** `comparison.md` (one column per run), `velocity_overlay.png` (segments labelled forward, backward, turn left, ...) and `joint_overlay_FR_thigh.png`.

### 9.3 What each plot shows

| File | Shows | What to look for |
|---|---|---|
| `plots/velocity_tracking.png` | command (black) vs measured forward speed and yaw rate | forward/backward reach ~75 % of the command; on-the-spot turning stays near 0 |
| `plots/joint_tracking_FR.png` | front-right leg: policy target vs actual angle | how closely the joints follow the targets |
| `plots/torque_power.png` | calf torques and total mechanical power | spikes = stumbles or hard contacts |
| `plots/attitude.png` (run B) | roll and pitch with the fall threshold (46°) | stays within a few degrees |
| `plots/foot_contacts.png` | foot-force gait diagram | real robot only (the simulator publishes no foot forces) |

### 9.4 Repeat

Do at least **3 runs per simulator**. The spread between repeats is the noise floor: a sim-vs-real difference only counts if it is clearly bigger than this spread.

---

## 10. End of a session

```bash
deactivate      # leave the Python environment
exit            # close the terminal
```
Nothing else needs saving: every run is in `runs/`. On Windows, `wsl --shutdown` in PowerShell frees the RAM; remember to redo step 4.4 next time.

### Checklist for every new session
1. `sudo ip link set lo multicast on`
2. `cd ~/go2-sim2real && source .venv/bin/activate`
3. New run name for every run.
4. After the run: `save_run.sh` → `analyze_run.py` → check the alignment line (run B).

---

## 11. Data format (shared by sim and real)

**`rl_sar.csv`** (from rl_sar's logger, 50 rows/s, starts when `1` is pressed). One row per policy step:
`tau_cal_0..11, tau_est_0..11, joint_pos_0..11, joint_pos_target_0..11, joint_vel_0..11, timestamp_ms, cmd_x, cmd_y, cmd_yaw`.

> ⚠️ **Joint order:** rl_sar logs joints in the **policy's** order, legs **FL, FR, RL, RR** (each hip, thigh, calf). Unitree messages and `dds.csv` use **FR, FL, RR, RL**. The mapping is `joint_mapping: [3,4,5,0,1,2,9,10,11,6,7,8]` in the HIMLoco config. Mixing them up swaps left and right legs in every plot ([T-19](04-troubleshooting.md#t-19)).

**`dds.csv`** (from `log_dds.py`, 200 rows/s):
`t_mono, tick, q_0..11, dq_0..11, tau_est_0..11, quat_w/x/y/z, gyro_x/y/z, acc_x/y/z, foot_force_0..3, base_px/py/pz, base_vx/vy/vz_world`.
- `t_mono` = Linux monotonic clock (the same clock as rl_sar's `timestamp_ms`, as long as both run on the same computer).
- `tick` = the robot's (or simulator's) own millisecond counter, used to correct the logger's arrival-time jitter.
- `base_*` columns are filled only in simulation (`rt/sportmodestate` is not available on the real robot while rl_sar controls it).

**Units:** rad, rad/s, N·m, m, m/s, s.
