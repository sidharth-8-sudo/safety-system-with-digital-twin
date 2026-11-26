#!/usr/bin/env bash
# Experiment 4: redo selected trials into the existing folder, then re-run the analysis.
# Usage: run_exp4_redo.sh <exp4 folder> <trial numbers, e.g. 1,2>
source /opt/ros/jazzy/setup.bash
source "$HOME/scara_safety_ws/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
cd "$HOME/scara_safety_ws/experiments"
OUT="$1"
python3 -u exp_record.py 4 "$OUT" "$2" 2>&1 | tee -a "$OUT/terminal_live_redo_$(date +%H%M).log"
python3 exp4_analyze.py "$OUT" | tee -a "$OUT/terminal_live_redo_$(date +%H%M).log"
read -rp "Press Enter to close." _
