#!/usr/bin/env bash
# Desktop shortcut: camera speed link (camera + detection + RViz, WRITES D300..D309 to the PLC).
# Stop with Ctrl+C in this window. The laptop will not suspend on lid close while it runs.
source /opt/ros/jazzy/setup.bash
source "$HOME/scara_safety_ws/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
if pgrep -f "ros2 launch" >/dev/null; then
    echo "Another ROS launch is already running (only one camera session at a time):"
    pgrep -af "ros2 launch"
    read -rp "Press Enter to close." _; exit 1
fi
echo "Starting camera link (writes the camera state to the PLC) ..."
systemd-inhibit --what=sleep:handle-lid-switch --who="scara camera link" --why="heartbeat to PLC" \
    ros2 launch scara_bringup real.launch.py plc_write:=true device:=cuda:0 \
    calibration_file:="$HOME/scara_calibration.yaml"
echo; read -rp "Camera link stopped. Press Enter to close this window." _
