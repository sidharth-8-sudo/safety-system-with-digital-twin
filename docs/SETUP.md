# SCARA camera safety monitor — ROS 2 Jazzy workspace (research prototype)

Orbbec Gemini EW → person/object detection → zones in robot frame → safety-state REQUEST → PLC (Modbus TCP)
→ the existing PLC program applies speed/stop → robot position read back → RViz2 + Gazebo twin.

> **Not a safety function.** Nothing here is safety-rated (camera, ROS 2, Python, Modbus TCP, standard PLC code).
> Use it for monitoring, research and as an additional speed-reduction layer. People must be protected by
> certified safety equipment (see the architecture document, section 16).

## Packages

| package | type | role |
|---|---|---|
| `scara_safety_msgs` | ament_cmake | `PersonDetection`, `PersonArray`, `SafetyState`, `PlcStatus` |
| `scara_description` | ament_cmake | xacro of the Epson T6-602S (+ gz_ros2_control tags for the twin), RViz config |
| `scara_perception` | ament_python | `person_detector` (YOLO + registered depth), `depth_intrusion` (class-agnostic point-cloud intrusion) |
| `scara_safety` | ament_python | `zone_monitor`: zones, dynamic arm zone, hysteresis, health checks → `/safety/state` |
| `scara_plc_bridge` | ament_python | `plc_bridge` (only node that talks to the PLC), `mock_plc`, PLC ST code, Epson SPEL+ task |
| `scara_calibration` | ament_python | ArUco-on-tool point registration (Kabsch), `publish_extrinsics` static TF |
| `scara_gazebo` | ament_python | Gazebo Harmonic world, simulated RGB-D camera, walking actor, twin relay |
| `scara_bringup` | ament_cmake | `sim.launch.py`, `real.launch.py`, `gazebo_twin.launch.py` |

## Install (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui ros-jazzy-depth-image-proc ros-jazzy-cv-bridge \
  ros-jazzy-image-transport ros-jazzy-image-transport-plugins ros-jazzy-compressed-image-transport \
  ros-jazzy-image-publisher ros-jazzy-camera-info-manager ros-jazzy-diagnostic-updater \
  ros-jazzy-diagnostic-msgs ros-jazzy-statistics-msgs ros-jazzy-backward-ros \
  libgflags-dev nlohmann-json3-dev libdw-dev python3-opencv python3-pytest
pip install --break-system-packages ultralytics          # YOLO (downloads yolo11n-seg.pt on first run)

mkdir -p ~/scara_safety_ws/src && cd ~/scara_safety_ws/src
# (copy these packages here)
git clone -b main https://github.com/orbbec/OrbbecSDK_ROS2.git   # main = v1 branch: Gemini E / EW support
sudo bash OrbbecSDK_ROS2/orbbec_camera/scripts/install_udev_rules.sh
sudo udevadm control --reload-rules && sudo udevadm trigger
cd ~/scara_safety_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Run

```bash
# 0. URDF only
ros2 launch scara_description display.launch.py
# 1. Full simulation (no hardware): Gazebo camera + walker + mock PLC
ros2 launch scara_bringup sim.launch.py
# 2. Camera only
ros2 launch orbbec_camera gemini_ew.launch.py depth_registration:=true enable_point_cloud:=true
# 3. Calibration (PLC bridge in read-only shadow mode)
ros2 launch scara_calibration calibrate.launch.py plc_host:=192.168.1.5
ros2 service call /calibration_capture/capture std_srvs/srv/Trigger   # x 10-15 poses
ros2 service call /calibration_capture/solve std_srvs/srv/Trigger
# 4. Real cell, shadow mode first (reads robot, never writes the PLC)
ros2 launch scara_bringup real.launch.py plc_write:=false calibration_file:=$HOME/scara_calibration.yaml
ros2 service call /depth_intrusion/learn_background std_srvs/srv/Trigger    # cell empty of people
# 5. Real cell, closed loop (after PLC FB is installed and tested)
ros2 launch scara_bringup real.launch.py plc_write:=true calibration_file:=$HOME/scara_calibration.yaml twin:=true
```

## Tests

```bash
colcon test --packages-select scara_safety scara_perception scara_calibration scara_plc_bridge
colcon test-result --verbose
# mock PLC by itself:   ros2 run scara_plc_bridge mock_plc --port 5020 --latch
```

`test_plc_link.py` runs a real Modbus TCP exchange against the mock PLC and checks GREEN/YELLOW/RED
speed mapping, robot stop, PLC watchdog → FAULT, and that Linux cannot write the PLC-owned block.
