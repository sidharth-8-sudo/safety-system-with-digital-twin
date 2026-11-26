' =====================================================================================
' Proposed Main.prg for the existing RC+ project (Epson T6, RC+ 7.x).
' Replaces the background tasks speed_control / test_1 with one task, cam_speed:
'   - keeps the existing behaviour: PHOTO_SEN on  => SpeedFactor 10
'   - adds the camera link:         CAM_CLEAR (input 543) off, or CAM_ALIVE (input 538) not toggling
'                                   for 1 s                 => SpeedFactor 10
'   - otherwise                                             => SpeedFactor 50 (as before)
'   - a speed change uses the tested prototype's sequence (Halt main, Wait 0.1, SpeedFactor, Resume main),
'     but only ONCE per change; the prototype halted/resumed on every sensor edge and every 0.1 s.
'
' gCamEnable = 0 (default after loading) ignores the camera completely => the cell behaves exactly as
' before. Set gCamEnable = 1 (e.g. from the Command window) to activate the camera link while commissioning.
' Global PRESERVE: a plain Global is reset to 0 at every program start, so "gCamEnable = 1" typed in the
' Command window was lost when the PLC/HMI started the next station program (2026-10-15: RED, Sw(543) = 0,
' but gCamEnable 0 and SpeedFactor 50). Preserved globals keep their value across starts and power cycles.
'
' RESEARCH PROTOTYPE - speed reduction only, NOT a protective safety function.
' VERIFY on the real controller:
'  - does a SpeedFactor change slow a motion already in progress, or only the next motion? (test T4)
'  - TaskState(cam_speed) with a function name (RC+ 7.5 manual); otherwise use the task number
'  - an endless NoPause task keeps the controller "Running" after a station program (main1..) ends.
'    Check that the PLC/HMI can still start the next station program; if not, move cam_speed into a
'    controller background task (BGMain, Controller > Preferences) instead of Xqt.
' Note: the original photo-sensor prototype (Halt main / Resume main around SpeedFactor) was tested in
' the cell and works (user, 2026-10-08); this task reuses that sequence. T4 still checks the reaction
' mid-move. The first SpeedFactor (curSF = -1, at task start) is set without halting.
' =====================================================================================
Global Preserve Integer gCamEnable

Function home_1_
	If Motor = Off Then
	Motor On
	EndIf
	' every station program (main0..main32) calls home_1_: start the task only once
	If TaskState(cam_speed) = 0 Then
		Xqt cam_speed, NoPause
	EndIf
	Power High
	Speed 50 ' 0-100
	Accel 50, 50 '100 100

Fend
Function main

Fend
Function cam_speed
	Integer lastAlive, curSF, wantSF
	Real tToggle
	TmReset 0
	lastAlive = Sw(538)               ' CAM_ALIVE (not 542: labelled TRIANGLE)
	tToggle = Tmr(0)
	curSF = -1
	Do
		If Sw(538) <> lastAlive Then
			lastAlive = Sw(538)
			tToggle = Tmr(0)
		EndIf

		wantSF = 50
		If Sw(PHOTO_SEN) = On Then
			wantSF = 10
		EndIf
		If gCamEnable = 1 Then
			If Sw(543) = Off Then        ' CAM_CLEAR off: person in yellow/red zone, or camera fault
				wantSF = 10
			EndIf
			If Tmr(0) - tToggle > 1.0 Then   ' CAM_ALIVE stopped toggling: laptop/PLC/HMI link lost
				wantSF = 10
			EndIf
		EndIf

		If wantSF <> curSF Then
			' same sequence as the tested photo-sensor prototype: brief halt, new speed, resume,
			' so the change applies to the motion in progress (not only to the next one)
			If curSF <> -1 Then
				Halt main
				Wait 0.1
			EndIf
			SpeedFactor wantSF
			If curSF <> -1 Then
				Resume main
			EndIf
			curSF = wantSF
		EndIf
		Wait 0.02
	Loop
Fend
