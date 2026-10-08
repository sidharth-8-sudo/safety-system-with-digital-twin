' ---------------------------------------------------------------------------------
' Epson RC+ (SPEL+) background task: publish the ACTUAL joint positions to the PLC
' over the fieldbus slave output words the PLC already reads.
' VERIFY: output word numbers in your RC+ fieldbus configuration, and PAgl/RealPos
' availability for your RC+ version. Offset encoding avoids signed-word issues:
'   word = value * scale + 32768      (PLC: value = (word - 32768) / scale)
'   J1, J2, J4 : 0.01 deg  (+-327 deg range)  -> J4 > 327 deg must be wrapped to +-180
'   J3         : 0.01 mm
' Start once from Main with:   Xqt PosReport, NoPause   (keeps running while paused)
' ---------------------------------------------------------------------------------
Function PosReport
    Integer seq
    Real j4
    Do
        OutW 32, Int(PAgl(RealPos, 1) * 100) + 32768
        OutW 33, Int(PAgl(RealPos, 2) * 100) + 32768
        OutW 34, Int(PAgl(RealPos, 3) * 100) + 32768
        j4 = PAgl(RealPos, 4)
        Do While j4 > 180
            j4 = j4 - 360
        Loop
        Do While j4 < -180
            j4 = j4 + 360
        Loop
        OutW 35, Int(j4 * 100) + 32768
        seq = (seq + 1) Mod 65536
        OutW 36, seq
        Wait 0.01
    Loop
Fend
