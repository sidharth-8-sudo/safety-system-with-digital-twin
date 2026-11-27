#!/usr/bin/env bash
# Redo selected trials of an experiment into its existing folder, then re-run that experiment's analysis.
# Usage: run_redo.sh <experiment number> <experiment folder> <trial numbers, e.g. 1,2>
source /opt/ros/jazzy/setup.bash
source "$HOME/scara_safety_ws/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
cd "$HOME/scara_safety_ws/experiments"
EXP="$1"; OUT="$2"; LOG="$OUT/terminal_live_redo_$(date +%H%M).log"
python3 -u exp_record.py "$EXP" "$OUT" "$3" 2>&1 | tee -a "$LOG"
python3 "exp${EXP}_analyze.py" "$OUT" | tee -a "$LOG"
read -rp "Press Enter to close." _
