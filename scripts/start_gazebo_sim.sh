#!/usr/bin/env bash
# Desktop shortcut: full Gazebo simulation with a mock PLC (no hardware, nothing sent to the real PLC).
# Stop with ONE Ctrl+C in this window (the launch cleans up Gazebo itself).
source /opt/ros/jazzy/setup.bash
source "$HOME/scara_safety_ws/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
if pgrep -f "ros2 launch" >/dev/null; then
    echo "Another ROS launch is already running:"
    pgrep -af "ros2 launch"
    read -rp "Press Enter to close." _; exit 1
fi
echo "Starting Gazebo simulation ..."
ros2 launch scara_bringup sim.launch.py device:=cuda:0
echo; read -rp "Simulation stopped. Press Enter to close this window." _
