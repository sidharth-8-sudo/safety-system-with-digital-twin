# Camera speed link for the lab cell: install and commissioning

Person in YELLOW (or RED) zone, or any fault in the chain => Epson robot drops from SpeedFactor 50 to 10.

**Research prototype, speed reduction only.** Camera, Linux, Modbus TCP, standard PLC code and the HMI copy
are not safety-rated. People must still be protected by the cell's certified safety equipment.

## Signal path

```
Laptop plc_bridge ──Modbus TCP──► PLC D300 heartbeat, D301 state, D302 ~state      (every 50 ms)
PLC POU CAM_SAFETY (CAM_SAFETY_cell.st)
    D201.15 CAM_CLEAR = link ok AND state GREEN
    D201.10 CAM_ALIVE = toggles every 200 ms while link ok
cell HMI (existing copy of D201) ──Modbus TCP──► Epson inputs 543 / 538
Epson task cam_speed (Main_cam_speed_cell.prg)
    SpeedFactor 50 only if CAM_CLEAR on AND CAM_ALIVE toggled within 1 s AND PHOTO_SEN off, else 10
```

Every failure (laptop, camera, network, PLC in STOP, HMI copy frozen) ends in SpeedFactor 10.

## 0. Before changing anything

- Back up the PLC project (ISPSoft upload) and the RC+ project on the day of the change.
- Robot stopped, nobody in the cell, the person responsible for the cell informed.

## 1. PLC (ISPSoft, Plc_Backup_250724_final)

1. Programs → new POU, language **ST**, name `CAM_SAFETY`; paste `CAM_SAFETY_cell.st` into the code editor.
   ISPSoft takes NO `PROGRAM` / `VAR..END_VAR` / `END_PROGRAM` lines in the code: declare the six local
   variables listed at the top of the file in the POU's local symbol table (Class VAR): wLastHb WORD,
   tStale TIMER, tBlink TIMER, bLinkOk BOOL, bValid BOOL, bAlive BOOL, bTick BOOL (ISPSoft 3.19 has no
   IEC TON type here; the timers use TMR/ZRST on Delta TIMER devices, RST is not available in ST).
2. Tasks → add `CAM_SAFETY` to **Cyclic task (0)** (where all cell programs run), **after** the existing robot-interface program.
3. Compile: 0 errors with the file as it is (2026-10-15). ISPSoft 3.19 accepts `D201.15` and `XOR 16#FFFF`;
   not accepted in ST: `PROGRAM/VAR` blocks, IEC `TON`, `RST` (use `ZRST(t, t)`), a timer inside an expression.
4. Download to the PLC (needs the PLC in STOP → robot stopped). Save the project.
5. Check online: with the laptop bridge NOT running, D300 stays 0 → `D201.10` and `D201.15` stay OFF.

## 2. Robot (RC+, the existing RC+ project)

1. I/O Labels: input 538 = `CAM_ALIVE`, input 543 = `CAM_CLEAR` (labels only, for the I/O monitor).
   Not 542: it is labelled TRIANGLE (SQUARE/CIRCLE/TRIANGLE on 540-542, unused so far).
2. Replace Main.prg with `Main_cam_speed_cell.prg` (keep the original: it is in the backup).
3. Build, load to the controller. `gCamEnable` starts at 0 → behaviour identical to before (photo sensor only).

## 3. Laptop

Prerequisite: the camera is mounted in its final position and calibrated (`~/scara_calibration.yaml`).
Without calibration the zones are not where they appear to be, and T2/T3 are meaningless.

```bash
ros2 launch scara_bringup real.launch.py plc_write:=true \
    calibration_file:=$HOME/scara_calibration.yaml
```
with `cell_safety_block_start: 300` in `scara_plc_bridge/config/plc_bridge.yaml` (rebuild after editing).
The bridge log must say `WRITE D300..D309 + READ`. It refuses any block outside `cell_layout.FREE_BLOCKS`.

## 4. Commissioning tests (robot at low speed, cell clear, one person at the E-stop)

| # | Action | Expected |
|---|---|---|
| T1 | Bridge running, cell empty | D301 = 1, RC+ I/O monitor: 543 ON, 538 toggling |
| T2 | Walk into YELLOW zone | 543 OFF within ~0.5 s (measure!) |
| T3 | `gCamEnable = 1` in RC+ Command window, run program, walk into YELLOW | robot slows to 10 % |
| T4 | Walk in **during** a long move | note whether the current move slows or only the next one |
| T5 | Stop the bridge (Ctrl+C) | 538 stops toggling → robot slows within ~1.5 s |
| T6 | Unplug the laptop Ethernet | same as T5 |
| T7 | Cover PHOTO_SEN with camera clear | still slows (existing behaviour kept) |
| T8 | Leave the zone | speed returns to 50 % only after the zone is clear (zone monitor release time 1 s) |

Measure and record the end-to-end delay (T2/T3). Zone sizes must be set from that measured delay
(ISO 13855 style S = K·T + C), not the other way round.

## Undo

- Robot: `gCamEnable = 0`, or load the original Main.prg from the backup.
- PLC: remove `CAM_SAFETY` from the task (D201.10/.15 then stay OFF; with `gCamEnable = 0` the robot ignores them).
- Laptop: `cell_safety_block_start: -1` or `plc_write:=false`.
