#!/usr/bin/env bash
# Smooth point cloud for RViz on its own (cell_preview / real / sim start it already). Safe to run twice.
if pgrep -f viz_cloud_container >/dev/null; then echo "RViz point cloud helper is already running - nothing to do."; exit 0; fi
source /opt/ros/jazzy/setup.bash
source "$HOME/scara_safety_ws/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
exec ros2 launch scara_bringup viz_cloud.launch.py
