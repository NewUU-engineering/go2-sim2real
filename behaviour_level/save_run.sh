#!/usr/bin/env bash
# save_run.sh - copy rl_sar's log into a run folder right after a run.
# rl_sar OVERWRITES policy/go2/motor.csv every time it starts, so run this before the next run.
#
# Usage:  ./save_run.sh <run_folder_name> ["notes about the run"]
# Example: ./save_run.sh 2026-11-26_um_L1_run1 "unitree_mujoco, L1 timetable, no problems"
set -euo pipefail
ROOT="$HOME/go2-sim2real"
NAME="${1:?give a run folder name, e.g. 2026-11-26_um_L1_run1}"
RUN="$ROOT/runs/$NAME"
SRC="$ROOT/rl_sar/policy/go2/motor.csv"

mkdir -p "$RUN"
if [ ! -s "$SRC" ]; then
  echo "ERROR: $SRC is missing or empty. Was rl_sar built with the logger patch, and did you press 1 (policy)?"
  exit 1
fi
if [ -e "$RUN/rl_sar.csv" ]; then
  echo "ERROR: $RUN/rl_sar.csv already exists. Pick a new name so old results are kept."
  exit 1
fi
cp "$SRC" "$RUN/rl_sar.csv"
{
  echo "# $NAME"
  echo "- saved: $(date '+%Y-%m-%d %H:%M')"
  echo "- rl_sar commit: $(git -C "$ROOT/rl_sar" log --oneline -1)"
  echo "- policy md5: $(md5sum "$ROOT/rl_sar/policy/go2/himloco/himloco.pt" | cut -d' ' -f1)"
  echo "- notes: ${2:-none}"
} > "$RUN/notes.md"
echo "Saved: $RUN/rl_sar.csv  ($(wc -l < "$RUN/rl_sar.csv") rows)"
[ -e "$RUN/dds.csv" ] && echo "dds.csv found too." || echo "No dds.csv here (fine for rl_sar's own sim)."
echo "Next: python behaviour_level/analyze_run.py runs/$NAME"
