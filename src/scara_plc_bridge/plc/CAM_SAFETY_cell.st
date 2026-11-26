(* =====================================================================================
   CAM_SAFETY  -  Delta AS228T (ISPSoft 3.19), Structured Text POU for the existing cell program.
   Camera speed-reduction link:  Linux (D300..D309)  ->  this POU  ->  D201.10 / D201.15
                                 -> cell HMI (existing copy of D201)  ->  Epson inputs 538 / 543

   RESEARCH PROTOTYPE - standard PLC code fed by a non-safety-rated camera over Modbus TCP.
   It only REDUCES speed. It is NOT a protective safety function; the cell's certified safety
   equipment (guards, E-stop, ...) stays responsible for protecting people.

   ISPSoft FORMAT: paste ONLY this file into the POU's code editor. ISPSoft does not accept
   PROGRAM / VAR ... END_VAR / END_PROGRAM in the code (compile 2026-10-15: error 6012 "Undefined
   identifier" on those lines). Declare the local variables in the POU's LOCAL SYMBOL TABLE (above the
   code editor), Class VAR:
       Identifier   Type
       wLastHb      WORD
       tStale       TIMER    (heartbeat unchanged for 500 ms => link lost)
       tBlink       TIMER    (200 ms clock for CAM_ALIVE)
       bLinkOk      BOOL
       bValid       BOOL
       bAlive       BOOL
       bTick        BOOL
   ISPSoft 3.19 offers no IEC TON type here, so the timers are Delta TIMER devices driven by TMR
   (100 ms units on the AS series: K5 = 500 ms, K2 = 200 ms) and cleared with ZRST (RST is not available in ST: error 6012). The timer variable
   used as an IF condition is its done contact (only there: in an expression it gives error 1003).
   The robot only needs a toggle within 1 s (Main_cam_speed_cell). COMPILED with 0 errors 2026-10-15.

   Inputs (written ONLY by the Linux plc_bridge, block confirmed free 2026-10-07):
     D300  heartbeat, incremented every Linux cycle (50 ms)
     D301  zone state: 0 FAULT, 1 GREEN, 2 YELLOW, 3 RED
     D302  bitwise complement of D301 (integrity check)
     D303..D309  diagnostics (min distance mm, persons, health flags, age ms, ...) - not used here
   Outputs (bits confirmed unused in the existing robot-interface program, 2026-10-07):
     D201.15  CAM_CLEAR  -> robot input 543: TRUE only while the link is healthy AND the state is GREEN
     D201.10  CAM_ALIVE  -> robot input 538: toggles every 200 ms while the link is healthy, else FALSE
              (moved from D201.14/542 on 2026-10-15: input 542 is labelled TRIANGLE in the existing RC+ project)
   The robot runs fast only while CAM_CLEAR = TRUE AND CAM_ALIVE keeps toggling. A stopped laptop, frozen
   camera, PLC in STOP or a frozen HMI copy therefore all end in "slow" on the robot.

   INSTALL: Cyclic task (0), placed AFTER the existing robot-interface program, which only writes D201 bits 0..7, 9, 11 (Find D201 2026-10-15: no other POU writes D201)
   (Find result 2026-10-07), so there is no overlap.
   The self-resetting tBlink gives a one-scan tick every 200 ms + 1 scan.
   ===================================================================================== *)

(* 1. Heartbeat watchdog: 500 ms = 10 missed Linux cycles *)
IF D300 = wLastHb THEN
    TMR(tStale, 5);              (* heartbeat unchanged: let the 500 ms timer run *)
ELSE
    ZRST(tStale, tStale);        (* heartbeat moved: restart (RST is not available in ISPSoft ST) *)
END_IF;
wLastHb := D300;
IF tStale THEN                   (* a timer contact is accepted only as an IF condition: "NOT tStale" in an *)
    bLinkOk := FALSE;            (* expression gave error 1003 "Command test error, LD" (2026-10-15)        *)
ELSE
    bLinkOk := TRUE;
END_IF;

(* 2. Integrity: valid state code and its complement *)
bValid := (D301 >= 1) AND (D301 <= 3) AND ((D302 AND 16#00FF) = (255 - D301));
(* Low byte of the complement only: always 0..255, so it does not matter whether ISPSoft treats D302 as
   signed INT (-4) or WORD (65532). The original "D302 = (D301 XOR 16#FFFF)" was always FALSE online
   (2026-10-15: D301 3, D302 65532, bValid FALSE -> CAM_CLEAR/CAM_ALIVE stayed off). *)

(* 3. Alive toggle, only while healthy *)
IF tBlink THEN
    ZRST(tBlink, tBlink);
    bTick := TRUE;
ELSE
    TMR(tBlink, 2);
    bTick := FALSE;
END_IF;
IF bLinkOk AND bValid THEN
    IF bTick THEN
        bAlive := NOT bAlive;
    END_IF;
ELSE
    bAlive := FALSE;
END_IF;

(* 4. Outputs to the robot (via the HMI's existing copy of D201) *)
D201.15 := bLinkOk AND bValid AND (D301 = 1);    (* CAM_CLEAR: GREEN only; YELLOW/RED/FAULT => slow *)
D201.10 := bAlive;                                (* CAM_ALIVE, robot input 538 *)
