#!/usr/bin/env bash
# Experiment 1 (detection distance accuracy): live measurement terminal, everything shown is logged.
source /opt/ros/jazzy/setup.bash
source "$HOME/scara_safety_ws/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
OUT="${1:-$HOME/scara_experiments/exp1_2026-11-26}"; ARM="${2:-aside}"
mkdir -p "$OUT"
cd "$HOME/scara_safety_ws/experiments"
script -q -a -f "$OUT/terminal_live_$(date +%Y-%m-%d_%H%M).log" -c "python3 -u exp1_measure.py '$OUT' '$ARM'"
read -rp "Press Enter to close." _
