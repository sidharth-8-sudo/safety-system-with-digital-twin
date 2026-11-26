' =====================================================================================
' CalibPoses.prg - moves the SCARA through the camera-calibration poses, one after another.
' Use with the laptop tool "SCARA Calibration" (auto_calib): it captures every pose by itself while the
' robot stands still, so nobody has to type anything per pose.
'
' Install: add this file to the RC+ project (File > Add or copy into the project folder) and Build.
' Run: RC+ Run window (F5) -> select function main60 -> Start.   Stop: Stop button, Quit All or E-stop.
' (Xqt cannot be used from the Command window. main60 is free: station programs use main0/1/2/4/8/16/32.)
'
' SAFETY: low power (Power Low, max 250 mm/s) and Speed 10. Keep the cell clear and one person at the E-stop.
' Every move is a Jump: up to Z = 0 (top of the stroke), across, then down - like the station programs.
' The 18 poses are the ones that worked in the calibration of 2026-10-16 (Tool 1, Lefty), in robot coordinates.
' Each pose: 8 s still (2 s settle + 3 s measurement + margin). Total about 3 minutes.
' At the end the robot lifts to Z = 0 and stops; move it home as usual.
'
' 2026-11-27: every pose now sets the J1 and J4 flags explicitly (J1F0: -180 < J1 <= 180, J1F1: J1 > 180;
' J4F0: -180 < J4 <= 180, J4F1: J4 > 180). Without them the controller kept the flags of the current position
' -> Error 4001 (Joint 4 at pose 1, then Joint 1 at pose 2: J1 = 232 deg is past the J1 limit, 222 deg is not).
' The flags reproduce the October joint angles (J4 -113..+201 deg, same gripper-cable twist as then).
' 2026-11-27 04:44: the rear-left poses 2-7 (J1 -128..-79 or 232..281 deg) are outside today's J1 range (stopped
' with Joint 1 at pose 6; -23 and 222 deg work) and were removed. Six poses were added instead: same X/Y/U as
' poses that ran, other height (pose 1b, 10b, ...), so all 18 use only joint angles the robot has just reached.
' Poses c1-c6 (added 04:55) fill the rear-right area between poses 16-18, the part of the workspace nearest the
' camera that today's J1 range allows (rear-centre/left would need J1 < -23 deg). Kept high (Z 0 / -40 mm) because
' they were not driven before - watch the first run. Their joint angles stay inside the ones already reached.
' Reduced to 16 poses (auto_calib needs >= 12 usable ones): dropped 1b, 9, 10b, 13b, 15, 16b, c3, c6.
' Poses are ordered by J1 (213 -> -23 deg), so J1 turns one way only - no swing through the whole cell.
' Point P990 is used as a scratch point (overwritten in memory only, not saved).
' =====================================================================================

Function main60
	Call calib_poses
Fend

Function calib_poses
	If Motor = Off Then
		Motor On
	EndIf
	Power Low
	Tool 1
	Speed 10
	Accel 10, 10
	Print "Calibration poses: start (16 poses, about 3 minutes)"

	Call calib_go(-413.2, -5.1, -82.4, 81.4, 1, 0)   '  1: pose 1  (J1 213, J4 -34 deg, 2.19 m from camera)
	Call calib_go(-282.5, 34.3, -67.2, 135.1, 1, 0)   '  2: pose 11  (J1 212, J4 34 deg, 2.19 m from camera)
	Call calib_go(-371.4, 31.9, -60.1, 65.2, 1, 0)   '  3: pose 10  (J1 212, J4 -36 deg, 2.20 m from camera)
	Call calib_go(-450.0, 116.0, -79.8, 66.9, 1, 0)   '  4: pose 8  (J1 194, J4 -43 deg, 2.29 m from camera)
	Call calib_go(295.1, 208.7, -73.4, 69.5, 0, 0)   '  5: pose 12  (J1 79, J4 78 deg, 2.32 m from camera)
	Call calib_go(492.9, 168.5, -11.8, 95.3, 0, 0)   '  6: pose 13  (J1 47, J4 93 deg, 2.28 m from camera)
	Call calib_go(376.2, -217.3, 0.0, 81.9, 0, 0)   '  7: pose 14  (J1 21, J4 152 deg, 1.96 m from camera)
	Call calib_go(415.3, -307.9, -84.8, 85.1, 0, 0)   '  8: pose 16  (J1 4, J4 152 deg, 1.96 m from camera)
	Call calib_go(237.6, -370.0, 0.0, 94.0, 0, 1)   '  9: pose 17  (J1 -5, J4 201 deg, 1.83 m from camera)
	Call calib_go(237.6, -370.0, -80.0, 94.0, 0, 1)   ' 10: pose 17b  (J1 -5, J4 201 deg, 1.89 m from camera)
	Call calib_go(320.0, -400.0, 0.0, 105.0, 0, 1)   ' 11: pose c5  (J1 -9, J4 197 deg, 1.82 m from camera)
	Call calib_go(380.0, -440.0, -40.0, 115.0, 0, 1)   ' 12: pose c4  (J1 -17, J4 195 deg, 1.84 m from camera)
	Call calib_go(200.0, -440.0, -40.0, 85.0, 0, 1)   ' 13: pose c1  (J1 -19, J4 194 deg, 1.81 m from camera)
	Call calib_go(320.0, -460.0, 0.0, 105.0, 0, 1)   ' 14: pose c2  (J1 -19, J4 194 deg, 1.79 m from camera)
	Call calib_go(247.9, -476.6, -66.9, 94.0, 0, 1)   ' 15: pose 18  (J1 -23, J4 193 deg, 1.82 m from camera)
	Call calib_go(247.9, -476.6, 0.0, 94.0, 0, 1)   ' 16: pose 18b  (J1 -23, J4 193 deg, 1.76 m from camera)

	Go Here :Z(0)
	Print "Calibration poses: done - press Enter on the laptop if it has not finished by itself"
Fend

Function calib_go(x As Real, y As Real, z As Real, u As Real, j1f As Integer, j4f As Integer)
	P990 = XY(x, y, z, u) /L
	J1Flag P990, j1f
	J4Flag P990, j4f
	Jump P990 LimZ 0
	Wait 8
Fend
