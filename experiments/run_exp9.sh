#!/usr/bin/env bash
# Experiment 9 (conventional vs camera link): guided recording, then graphs.
source /opt/ros/jazzy/setup.bash
source "$HOME/scara_safety_ws/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
cd "$HOME/scara_safety_ws/experiments"
LOG="$HOME/scara_experiments/.live_terminal.log"
python3 -u exp_record.py 9 2>&1 | tee "$LOG"
OUT=$(ls -d "$HOME"/scara_experiments/exp9_2*/ 2>/dev/null | tail -1)
[ -n "$OUT" ] && { mv "$LOG" "$OUT/terminal_live.log"; python3 exp9_analyze.py "$OUT" | tee -a "$OUT/terminal_live.log"; }
read -rp "Press Enter to close." _
