(* =====================================================================================
   CAM_SAFETY  -  Delta AS228T (ISPSoft 3.19), Structured Text POU for the existing cell program.
   Camera speed-reduction link:  Linux (D300..D309)  ->  this POU  ->  D201.14 / D201.15
                                 -> cell HMI (existing copy of D201)  ->  Epson inputs 542 / 543

   RESEARCH PROTOTYPE - standard PLC code fed by a non-safety-rated camera over Modbus TCP.
   It only REDUCES speed. It is NOT a protective safety function; the cell's certified safety
   equipment (guards, E-stop, ...) stays responsible for protecting people.

   Inputs (written ONLY by the Linux plc_bridge, block confirmed free):
     D300  heartbeat, incremented every Linux cycle (50 ms)
     D301  zone state: 0 FAULT, 1 GREEN, 2 YELLOW, 3 RED
     D302  bitwise complement of D301 (integrity check)
     D303..D309  diagnostics (min distance mm, persons, health flags, age ms, ...) - not used here
   Outputs (bits confirmed unused in the existing robot-interface program):
     D201.15  CAM_CLEAR  -> robot input 543: TRUE only while the link is healthy AND the state is GREEN
     D201.14  CAM_ALIVE  -> robot input 542: toggles every 250 ms while the link is healthy, else FALSE
   The robot runs fast only while CAM_CLEAR = TRUE AND CAM_ALIVE keeps toggling. A stopped laptop, frozen
   camera, PLC in STOP or a frozen HMI copy therefore all end in "slow" on the robot.

   INSTALL: Tasks -> add this POU to the cyclic task AFTER the existing robot-interface program. the existing robot-interface program only writes D201 bits
   0..7, 9, 11 (found with ISPSoft Find), so there is no overlap. Let ISPSoft allocate the local variables.
   VERIFY when compiling: bit-of-word syntax (D201.15) and the TON function block of your ISPSoft version.
   If ISPSoft treats D301/D302 as signed INT, the complement check still holds (both sides are the same
   16-bit pattern); if it complains about mixing WORD and INT, compare INT_TO_WORD(D302) with
   INT_TO_WORD(D301) XOR 16#FFFF instead.
   The one-shot oscillator (tonBlink fed with its own NOT Q) toggles every 250 ms + 1 scan.
   ===================================================================================== *)
PROGRAM CAM_SAFETY
VAR
    wLastHb   : WORD;
    tonStale  : TON;     (* heartbeat unchanged for 500 ms => link lost *)
    tonBlink  : TON;     (* 250 ms clock for CAM_ALIVE *)
    bLinkOk   : BOOL;
    bValid    : BOOL;
    bAlive    : BOOL;
END_VAR

(* 1. Heartbeat watchdog: 500 ms = 10 missed Linux cycles *)
tonStale(IN := (D300 = wLastHb), PT := T#500MS);
wLastHb := D300;
bLinkOk := NOT tonStale.Q;

(* 2. Integrity: valid state code and its complement *)
bValid := (D301 >= 1) AND (D301 <= 3) AND (D302 = (D301 XOR 16#FFFF));

(* 3. Alive toggle, only while healthy *)
tonBlink(IN := NOT tonBlink.Q, PT := T#250MS);
IF bLinkOk AND bValid THEN
    IF tonBlink.Q THEN
        bAlive := NOT bAlive;
    END_IF;
ELSE
    bAlive := FALSE;
END_IF;

(* 4. Outputs to the robot (via the HMI's existing copy of D201) *)
D201.15 := bLinkOk AND bValid AND (D301 = 1);    (* CAM_CLEAR: GREEN only; YELLOW/RED/FAULT => slow *)
D201.14 := bAlive;                                (* CAM_ALIVE *)
END_PROGRAM
