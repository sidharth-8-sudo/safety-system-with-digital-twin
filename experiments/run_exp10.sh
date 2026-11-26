#!/usr/bin/env bash
# Experiment 10 (RViz vs real robot): measurement terminal, then graphs. Needs the camera session (joint_source:=plc).
source /opt/ros/jazzy/setup.bash
source "$HOME/scara_safety_ws/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
cd "$HOME/scara_safety_ws/experiments"
OUT="${1:-$HOME/scara_experiments/exp10_$(date +%F)}"
mkdir -p "$OUT"
script -q -a -f "$OUT/terminal_live_$(date +%Y-%m-%d_%H%M).log" -c "python3 -u exp10_measure.py '$OUT'"
python3 exp10_analyze.py "$OUT"
read -rp "Press Enter to close." _
