# Camera-based speed monitoring for an industrial SCARA robot

**ROS 2 Jazzy · Python · YOLO · RGB-D perception · Modbus TCP · Delta PLC (IEC 61131-3 ST) · Epson SPEL+ · Gazebo Harmonic**

A depth camera watches the work cell of an **Epson T6 SCARA**. People and objects are detected, located in the
robot's coordinate frame and checked against **GREEN / YELLOW / RED zones** that also follow the moving arm.
The result is sent to the cell's **PLC**, which asks the robot to **slow down when someone enters the yellow zone**.
Every failure in the chain (camera, laptop, network, PLC, HMI link) ends in *slow*, never in *fast*.

> **Not a safety function.** Camera, Linux, Modbus TCP and standard PLC code are not safety-rated. This is a
> research prototype of an *additional* speed-reduction layer on top of a cell's certified safety equipment.

![Adjustable camera mount](docs/images/camera_mount.png)

## How it works

```mermaid
flowchart LR
    CAM[Orbbec Gemini EW<br/>RGB-D camera] --> DET[YOLO person detector<br/>+ depth intrusion]
    DET --> ZON[Zone monitor<br/>static + arm-following zones<br/>hysteresis, health checks]
    PLC1[(PLC registers<br/>robot X/Y/Z/U)] --> BR[PLC bridge<br/>Modbus TCP 20 Hz]
    BR -->|joint states via IK| ZON
    ZON -->|GREEN/YELLOW/RED| BR
    BR -->|heartbeat + state + ~state| PLC2[PLC routine<br/>watchdog, integrity check]
    PLC2 -->|CAM_CLEAR + CAM_ALIVE toggle| ROB[Epson SPEL+ task<br/>SpeedFactor 50 % / 10 %]
    BR --> VIZ[RViz digital twin<br/>Gazebo simulation]
```

| Layer | What it does | Where |
|---|---|---|
| Perception | YOLO segmentation on the colour image + registered depth → 3-D person positions; class-agnostic point-cloud intrusion with self-filtering of the robot arm | `src/scara_perception` |
| Zones | Cylinders/polygons in the robot frame plus a dynamic zone around the arm (forward kinematics from live joints); hysteresis and release time; FAULT on stale camera, perception or joint data | `src/scara_safety` |
| PLC bridge | Minimal Modbus TCP client; reads the robot's live X/Y/Z/U from the PLC and converts it to joints (SCARA inverse kinematics); writes a heartbeat-protected safety block, only to whitelisted free registers | `src/scara_plc_bridge` |
| PLC | Structured-Text routine: heartbeat watchdog (500 ms), complement check of the state word, "alive" bit that toggles only while healthy | `src/scara_plc_bridge/plc/CAM_SAFETY_cell.st` |
| Robot | SPEL+ background task: full speed only while *zone clear* is on **and** the alive bit keeps toggling | `src/scara_plc_bridge/plc/Main_cam_speed_cell.prg` |
| Calibration | Camera-to-robot registration from an ArUco marker on the tool (Kabsch), also solving the marker's offset on the tool from rotated poses; leave-one-out error report | `src/scara_calibration` |
| Simulation | Gazebo world with an RGB-D camera, a walking person and a mock PLC running the same watchdog logic | `src/scara_gazebo`, `src/scara_bringup` |
| Hardware | Parametric, support-free PLA tilt mount for the camera (OpenSCAD + STL) | `hardware/camera_mount` |

## Design decisions worth noting

- **Fail-safe by construction.** The robot only runs fast while a bit is *actively toggling*; a frozen laptop,
  crashed camera driver, unplugged cable, PLC in STOP or a stuck HMI copy all stop the toggling.
- **The camera can only lower the speed.** The existing PLC/robot program keeps control; "most restrictive wins".
- **Read-only first.** On the real cell the bridge was run in shadow mode (read-only) for commissioning; writing is
  opt-in, limited to one 10-register block that was verified unused.
- **Integration with an existing cell.** The PLC register map, the HMI-based robot I/O path and the robot's I/O
  were reverse-engineered from the running system and program backups before anything was changed.
- **Kinematics from CAD.** Link lengths and heights come from the vendor CAD; URDF, CAD model and the safety code's
  forward kinematics agree to 1e-16 over random poses (tested).

## Status

| | |
|---|---|
| Simulation (Gazebo + mock PLC): detection → zones → speed 100 % / 30 % / 0 % | ✅ working |
| Real cell: live robot pose from the PLC at 20 Hz, digital twin in RViz | ✅ working (read-only) |
| Camera calibration on the real cell (practice position) | ✅ 12 poses, 3.9 mm RMS, camera-vs-robot check 2.5 mm |
| Dry run on the real cell (no robot control): person detection → RED zone, release after 1 s | ✅ working |
| Camera → PLC → robot speed link | 📝 designed, reviewed, not yet commissioned |
| Unit tests (zones, filters, kinematics, Modbus link, calibration solver) | ✅ 34 passing, run in CI |

## Quick start (simulation, no hardware)

```bash
# Ubuntu 24.04 + ROS 2 Jazzy; full dependency list in docs/SETUP.md
git clone <this repository> ~/scara_ws                             # the repository is the workspace
cd ~/scara_ws/src && git clone -b main https://github.com/orbbec/OrbbecSDK_ROS2.git   # camera driver
cd ~/scara_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch scara_bringup sim.launch.py
```

Tests (no ROS needed):

```bash
pip install numpy pyyaml pytest
PYTHONPATH=src/scara_safety:src/scara_perception:src/scara_calibration:src/scara_plc_bridge \
  python3 -m pytest -q src/*/test
```

More: [setup and run commands](docs/SETUP.md) · [camera speed link: install and commissioning](src/scara_plc_bridge/plc/CELL_CAMERA_LINK.md) · [robot meshes](src/scara_description/meshes/README.md)

## Repository layout

```
src/
  scara_safety_msgs   messages (PersonDetection, SafetyState, PlcStatus)
  scara_description   Epson T6 URDF/xacro (CAD kinematics), RViz config
  scara_perception    person detector, depth intrusion
  scara_safety        zone monitor
  scara_plc_bridge    Modbus TCP bridge, mock PLC, PLC + SPEL+ code
  scara_calibration   camera-robot calibration
  scara_gazebo        simulation world, twin
  scara_bringup       launch files (sim, real cell, preview, Gazebo twin)
hardware/camera_mount adjustable PLA camera mount
```

## License

MIT, see [LICENSE](LICENSE). The Epson robot CAD meshes are not included (vendor files).
