#!/usr/bin/env bash
# Desktop shortcut: guided camera calibration (camera + read-only PLC bridge + automatic capture),
# then optional background re-learning and an empty-cell check. Nothing is written to the PLC.
set -m      # background jobs get their own process group, so they can be stopped with SIGINT
source /opt/ros/jazzy/setup.bash
source "$HOME/scara_safety_ws/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
LOGDIR="$HOME/.ros/scara_calibration_logs"; mkdir -p "$LOGDIR"
STAMP=$(date +%Y%m%d-%H%M%S)

pause() { echo; read -rp "$1" _; }

if pgrep -f "ros2 launch" >/dev/null; then
    echo "Another ROS launch is already running (only one camera session at a time):"
    pgrep -af "ros2 launch"
    pause "Stop it first, then start the calibration again. Press Enter to close."; exit 1
fi

stop_launch() {   # $1 = pid
    [ -n "$1" ] && kill -0 "$1" 2>/dev/null || return 0
    kill -INT "$1" 2>/dev/null
    for _ in $(seq 20); do kill -0 "$1" 2>/dev/null || return 0; sleep 1; done
    kill -TERM "$1" 2>/dev/null
}
LPID=""
trap 'stop_launch "$LPID"' EXIT

echo "Starting the camera and the robot position (read-only) ..."
ros2 launch scara_calibration calibrate.launch.py enable_color_auto_exposure:=false color_exposure:=1000000 \
    color_width:=1280 color_height:=720 >"$LOGDIR/calibration_$STAMP.log" 2>&1 &
LPID=$!

# also keep the messages (why a pose was not saved, verdict) in a log file; stdin stays on the terminal for Enter
PYTHONUNBUFFERED=1 ros2 run scara_calibration auto_calib 2>&1 | tee "$LOGDIR/auto_calib_$STAMP.log"
RC=${PIPESTATUS[0]}
stop_launch "$LPID"; LPID=""

if [ $RC -ne 0 ]; then
    [ $RC -eq 2 ] && echo "The calibration was NOT saved. Check the reasons above and run it again."
    pause "Press Enter to close this window."; exit $RC
fi

echo
echo "The calibration is saved. Next: re-learn the empty-cell background (about 1 minute)."
echo "  - remove the marker from the gripper"
echo "  - move the robot to its rest position"
echo "  - everybody out of the camera view (also chairs and bags where they normally stay)"
read -rp "Press Enter when ready, or type n and Enter to skip: " ans
if [ "$ans" = "n" ] || [ "$ans" = "N" ]; then
    echo "Skipped. Without a new background the system may see false objects - do it before using the camera link."
    pause "Press Enter to close this window."; exit 0
fi

[ -f "$HOME/scara_background.npy" ] && cp "$HOME/scara_background.npy" "$HOME/scara_background_$STAMP.npy"
echo "Starting the camera with detection (read-only) ..."
ros2 launch scara_bringup cell_preview.launch.py joint_source:=plc camera:=true detect_people:=true \
    device:=cuda:0 calibration_file:="$HOME/scara_calibration.yaml" >"$LOGDIR/background_$STAMP.log" 2>&1 &
LPID=$!
for i in $(seq 90); do
    grep -q "person detector ready" "$LOGDIR/background_$STAMP.log" 2>/dev/null && break
    printf "\rwaiting for the detection to start ... %d s" "$i"; sleep 1
done
echo
sleep 5
if ros2 service call /depth_intrusion/learn_background std_srvs/srv/Trigger >/dev/null 2>&1; then
    for i in $(seq 30); do
        grep -q "background learned" "$LOGDIR/background_$STAMP.log" && break; sleep 1
    done
    grep "background learned" "$LOGDIR/background_$STAMP.log" | tail -1 | sed 's/.*\] //'
    sleep 3
    ros2 run scara_calibration auto_calib empty-check
else
    echo "ERROR: could not reach the detection - see $LOGDIR/background_$STAMP.log"
fi
stop_launch "$LPID"; LPID=""
pause "Done. Press Enter to close this window."
