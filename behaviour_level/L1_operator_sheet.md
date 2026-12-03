# L1 operator call sheet (real Go2 + rl_sar keyboard)

rl_sar's keyboard commands are **exact steps**, so a person can reproduce the L1 test exactly:
`W` = forward +0.1 m/s · `S` = −0.1 m/s · `Q` = turn left +0.1 rad/s · `E` = turn right −0.1 rad/s · `Space` = all commands back to 0.
(Checked in rl_sar `376d42c`, `library/core/rl_sdk/rl_sdk.cpp`. Needs the `command_limits` and `keyboard_when_sticks_idle` patches.)

**Roles:** operator at the rl_sar keyboard · spotter watches the robot and reads the times aloud from a stopwatch · a third person (or a tripod) films the run from the side with the stopwatch in view.
**Before starting:** Go2 Safety Protocol checklist, 3 m clear zone, keep the handheld remote's sticks untouched (moving them overrides the keyboard), our logger `log_dds.py` running. **The robot lies on the floor before `rl_real_go2` starts:** it switches Unitree's controller off without lying the robot down, and the legs go slack for a moment. Coming straight from Part A, the robot is already lying with the controller off.

**t = 0 is the moment you press `1`** (policy starts). rl_sar's logger starts at that moment.

| Stopwatch | Segment | Press | Command after pressing |
|---|---|---|---|
| press `0`, wait until standing | get-up | `0` | — |
| **0:00**, start stopwatch | stand | `1` | 0 / 0 |
| 0:03 | forward | `W` `W` `W` | vx 0.3 |
| 0:07 | stop | `Space` | 0 |
| 0:10 | backward | `S` `S` `S` | vx −0.3 |
| 0:14 | stop | `Space` | 0 |
| 0:17 | turn left on the spot | `Q` ×5 | yaw +0.5 |
| 0:21 | stop | `Space` | 0 |
| 0:24 | turn right on the spot | `E` ×5 | yaw −0.5 |
| 0:28 | stop | `Space` | 0 |
| 0:31 | arc left | `W` `W` `Q` `Q` `Q` | vx 0.2, yaw 0.3 |
| 0:35 | stop | `Space` | 0 |
| 0:38 | end | stop logger; lie down → damping (Safety Protocol) | — |

- Press keys quickly (within ~0.5 s of the call). Small timing errors don't matter: `analyze_run.py` ignores the first 1 s of every segment.
- If you press a key too many times, press `Space`, then retype the whole segment's keys.
- **Abort at any time:** `Space` (stop walking) → `9` (lie down, then soft) → `P` (soft at once) → battery off. Any fall → stop the session.
- **Second way to stop, from the remote** (works even if the laptop terminal lost focus): `B` = lie down, `L1` + `X` = soft. Never press `A` (stand up) or touch the sticks.
- After each run: `./behaviour_level/save_run.sh <name> "notes"` then `python behaviour_level/analyze_run.py runs/<name>`; write down the floor type and anything odd you saw.
