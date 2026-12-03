#!/usr/bin/env bash
# check_env.sh - read-only check that this laptop is ready for the Go2 sim2real tests.
# It changes nothing and never talks to the robot's motors.
#
#   ./setup/check_env.sh            # simulation checks
#   ./setup/check_env.sh enp3s0     # + real-robot network checks on that interface
ROOT="$HOME/go2-sim2real"
IFACE="${1:-}"
ok=0; bad=0
pass() { echo "  [OK]   $1"; ok=$((ok+1)); }
fail() { echo "  [FIX]  $1"; bad=$((bad+1)); }

echo "== Workspace"
[ "$(cd "$(dirname "$0")/.." && pwd)" = "$ROOT" ] && pass "repo is at $ROOT" \
  || fail "repo must be at $ROOT (save_run.sh and autopilot.py use that path)"
for d in behaviour_level joint_level; do [ -d "$ROOT/$d" ] && pass "$d/ present" || fail "$d/ missing"; done

echo "== rl_sar (behaviour level)"
if [ -d "$ROOT/rl_sar/.git" ]; then
  log=$(git -C "$ROOT/rl_sar" log --oneline -4)
  echo "$log" | grep -q "376d42c" && pass "based on commit 376d42c" || fail "rl_sar is not on 376d42c (guide 03, step 3.2)"
  S="$ROOT/rl_sar/src/rl_sar"
  grep -q "timestamp_ms,cmd_x" "$S/library/core/rl_sdk/rl_sdk.cpp" && pass "logger patch in the code" || fail "logger patch missing (guide 03, step 3.3)"
  grep -q "Safety cap for the sim2real" "$S/library/core/rl_sdk/rl_sdk.cpp" && pass "command cap patch in the code" || fail "command cap patch missing (guide 03, step 3.3)"
  grep -q "sticks_were_active" "$S/src/rl_real_go2.cpp" && pass "keyboard/stick patch in the code" || fail "keyboard/stick patch missing (guide 03, step 3.3)"
  [ -z "$(git -C "$ROOT/rl_sar" status --porcelain --untracked-files=no)" ] && pass "no uncommitted changes in rl_sar" || fail "rl_sar has uncommitted changes (git -C rl_sar status)"
  for b in rl_sim_mujoco rl_real_go2; do
    [ -x "$ROOT/rl_sar/cmake_build/bin/$b" ] && pass "$b built" || fail "$b not built (guide 03, step 3.4)"
  done
  md5=$(md5sum "$ROOT/rl_sar/policy/go2/himloco/himloco.pt" 2>/dev/null | cut -d' ' -f1)
  [ "$md5" = "80875bb1713e4d6bcd179da5d1842251" ] && pass "policy md5 matches" || fail "policy md5 is '$md5', expected 80875bb1713e4d6bcd179da5d1842251"
else
  fail "rl_sar not cloned at $ROOT/rl_sar (guide 03, step 3.2)"
fi

echo "== Simulators"
[ -x "$ROOT/unitree_mujoco/simulate/build/unitree_mujoco" ] && pass "unitree_mujoco (C++) built" || fail "unitree_mujoco not built (guide 03, step 4.3)"
G="$ROOT/unitree_mujoco/unitree_robots/go2"
[ -f "$G/scene_flat.xml" ] && pass "scene_flat.xml in unitree_mujoco" || fail "scene_flat.xml missing in $G (guide 03, step 4.3)"
[ -f "$G/scene_fixed.xml" ] && [ -f "$G/scene_hung.xml" ] && pass "scene_fixed.xml and scene_hung.xml (Part A) in unitree_mujoco" || fail "Part A scenes missing: python3 joint_level/make_fixed_scene.py $G"

echo "== Python"
PY="$ROOT/.venv/bin/python"
if [ -x "$PY" ]; then
  "$PY" -c "import unitree_sdk2py, cyclonedds, numpy, pandas, matplotlib, mujoco" 2>/dev/null \
    && pass "venv has unitree_sdk2py, cyclonedds, numpy, pandas, matplotlib, mujoco" \
    || fail "a package is missing in $ROOT/.venv (guide 03, step 5)"
  pass "python: $("$PY" --version 2>&1)"
else
  fail "no venv at $ROOT/.venv (guide 03, step 5)"
fi

echo "== Network"
ip link show lo | head -1 | grep -q MULTICAST && pass "multicast on lo (simulation)" \
  || fail "multicast off on lo: sudo ip link set lo multicast on"
if [ -n "$IFACE" ]; then
  ip -4 addr show "$IFACE" 2>/dev/null | grep -q "192.168.123." && pass "$IFACE has a 192.168.123.x address" \
    || fail "$IFACE has no 192.168.123.x address (set 192.168.123.99/24 on the wired connection)"
  ping -c 2 -W 1 192.168.123.161 >/dev/null 2>&1 && pass "robot answers at 192.168.123.161" \
    || fail "robot does not answer at 192.168.123.161 (cable, robot power, address)"
fi

echo
echo "$ok OK, $bad to fix."
[ "$bad" -eq 0 ]
