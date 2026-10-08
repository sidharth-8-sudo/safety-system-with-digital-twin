(* =====================================================================================
   FB_RosSafetyLink  -  IEC 61131-3 Structured Text (CODESYS / TwinCAT / Siemens SCL-like)
   ADDITIVE interface between the Linux/ROS 2 safety monitor and the EXISTING PLC program.

   - The existing program keeps full control of the robot.
   - This block only produces a SPEED LIMIT and a STOP REQUEST that the existing program
     combines with its own commands using "most restrictive wins".
   - RESEARCH PROTOTYPE: this is standard (non-safety) PLC code fed by a non-safety-rated
     camera over a non-safety protocol. It is NOT a protective safety function.
   ===================================================================================== *)

TYPE E_RosSafety : (FAULT := 0, GREEN := 1, YELLOW := 2, RED := 3); END_TYPE

FUNCTION_BLOCK FB_RosSafetyLink
VAR_INPUT
    aLinuxIn        : ARRAY[0..9] OF WORD;   (* Modbus holding registers 0..9, written by Linux only *)
    tWatchdog       : TIME := T#500MS;       (* > 5 x Linux cycle (50 ms) + network jitter *)
    uSpeedYellowPct : UINT := 30;            (* defined by the risk assessment, not by ROS *)
    bLatchStops     : BOOL := TRUE;          (* RED/FAULT need a manual reset before full speed *)
    bResetRequest   : BOOL;                  (* operator reset button / HMI, rising edge *)
    bEnableLink     : BOOL := TRUE;          (* commissioning switch: FALSE = ignore ROS entirely *)
END_VAR
VAR_OUTPUT
    eEffectiveState : E_RosSafety;
    uSpeedLimitPct  : UINT;                  (* 0..100, combine with MIN() *)
    bStopRequest    : BOOL;                  (* feed into the EXISTING pause/stop routine *)
    bLinkOk         : BOOL;
    bFaultLatched   : BOOL;
END_VAR
VAR
    wLastHeartbeat  : WORD;
    tonWatchdog     : TON;
    rtReset         : R_TRIG;
    uState          : UINT;
    bIntegrityOk    : BOOL;
END_VAR

(* 1. Heartbeat watchdog: the Linux bridge increments register 0 every cycle *)
tonWatchdog(IN := (aLinuxIn[0] = wLastHeartbeat), PT := tWatchdog);
wLastHeartbeat := aLinuxIn[0];
bLinkOk := NOT tonWatchdog.Q;

(* 2. Integrity: register 2 must be the bitwise complement of register 1 *)
uState := WORD_TO_UINT(aLinuxIn[1]);
bIntegrityOk := (uState <= 3) AND (aLinuxIn[2] = (aLinuxIn[1] XOR 16#FFFF));

(* 3. Effective state - anything unexpected collapses to FAULT *)
IF NOT bEnableLink THEN
    eEffectiveState := GREEN;                (* link disabled by commissioning switch *)
ELSIF NOT bLinkOk OR NOT bIntegrityOk THEN
    eEffectiveState := FAULT;
ELSE
    eEffectiveState := UINT_TO_INT(uState);  (* adapt the cast to your PLC dialect *)
END_IF;

(* 4. Latch RED / FAULT until reset (only accepted when the zone is clear and the link healthy) *)
rtReset(CLK := bResetRequest);
IF bLatchStops AND (eEffectiveState = RED OR eEffectiveState = FAULT) THEN
    bFaultLatched := TRUE;
END_IF;
IF rtReset.Q AND (eEffectiveState = GREEN OR eEffectiveState = YELLOW) THEN
    bFaultLatched := FALSE;
END_IF;

(* 5. Map state -> limit. The PLC, not ROS, owns these numbers. *)
CASE eEffectiveState OF
    GREEN:  uSpeedLimitPct := 100;
    YELLOW: uSpeedLimitPct := uSpeedYellowPct;
ELSE        uSpeedLimitPct := 0;             (* RED and FAULT *)
END_CASE;
IF bFaultLatched THEN uSpeedLimitPct := 0; END_IF;
bStopRequest := (uSpeedLimitPct = 0);
END_FUNCTION_BLOCK


(* =====================================================================================
   Integration in the EXISTING main program - the only lines that change.
   ===================================================================================== *)
PROGRAM MAIN_Integration_Example
VAR
    fbRos           : FB_RosSafetyLink;
    aModbusLinux    : ARRAY[0..9]  OF WORD;   (* mapped to Modbus server holding regs 0..9   *)
    aModbusToLinux  : ARRAY[0..15] OF WORD;   (* mapped to Modbus server holding regs 100..115 *)
    uSpeedFromWindows : UINT;                 (* EXISTING: speed requested by the Windows program *)
    bExistingPause  : BOOL;                   (* EXISTING: pause conditions already in the program *)
    uSpeedToRobot   : UINT;                   (* EXISTING output to the robot controller *)
    bPauseToRobot   : BOOL;
    diJ1_mdeg, diJ2_mdeg, diJ3_um, diJ4_mdeg : DINT;  (* from robot controller (fieldbus/IO), converted *)
    uHb, uSeq       : UINT;
    (* placeholders for signals that ALREADY exist in your program - map, don't redeclare *)
    bHmiResetButton, bRobotRunning, bSafeguardOpen, bEStopActive : BOOL;
    uOperatingMode  : UINT;
END_VAR

fbRos(aLinuxIn := aModbusLinux, bResetRequest := bHmiResetButton);

(* ---- most restrictive wins: neither Windows nor ROS can raise the speed above the other ---- *)
uSpeedToRobot := MIN(uSpeedFromWindows, fbRos.uSpeedLimitPct);
bPauseToRobot := bExistingPause OR fbRos.bStopRequest;
(* ... the existing code that sends uSpeedToRobot / bPauseToRobot to the Epson controller stays as is ... *)

(* ---- feedback block for Linux (read-only for Linux) ---- *)
uHb := uHb + 1;
aModbusToLinux[0] := UINT_TO_WORD(uHb);
aModbusToLinux[1] := INT_TO_WORD(fbRos.eEffectiveState);
aModbusToLinux[2] := UINT_TO_WORD(uSpeedToRobot);
aModbusToLinux[3] := SHL(BOOL_TO_WORD(bRobotRunning),0) OR SHL(BOOL_TO_WORD(bPauseToRobot),1)
                  OR SHL(BOOL_TO_WORD(bSafeguardOpen),2) OR SHL(BOOL_TO_WORD(bEStopActive),3)
                  OR SHL(BOOL_TO_WORD(fbRos.bLinkOk),4) OR SHL(BOOL_TO_WORD(fbRos.bFaultLatched),5);
aModbusToLinux[4] := UINT_TO_WORD(uOperatingMode);
aModbusToLinux[5]  := DWORD_TO_WORD(SHR(DINT_TO_DWORD(diJ1_mdeg),16));  aModbusToLinux[6]  := DWORD_TO_WORD(DINT_TO_DWORD(diJ1_mdeg));
aModbusToLinux[7]  := DWORD_TO_WORD(SHR(DINT_TO_DWORD(diJ2_mdeg),16));  aModbusToLinux[8]  := DWORD_TO_WORD(DINT_TO_DWORD(diJ2_mdeg));
aModbusToLinux[9]  := DWORD_TO_WORD(SHR(DINT_TO_DWORD(diJ3_um),16));    aModbusToLinux[10] := DWORD_TO_WORD(DINT_TO_DWORD(diJ3_um));
aModbusToLinux[11] := DWORD_TO_WORD(SHR(DINT_TO_DWORD(diJ4_mdeg),16));  aModbusToLinux[12] := DWORD_TO_WORD(DINT_TO_DWORD(diJ4_mdeg));
aModbusToLinux[13] := UINT_TO_WORD(uSeq);    (* increment whenever new joint values arrive from the robot *)
END_PROGRAM
