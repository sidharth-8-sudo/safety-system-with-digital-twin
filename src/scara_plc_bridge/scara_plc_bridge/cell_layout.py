"""Register layout of the EXISTING cell PLC program (Delta AS228T + Epson T6).

Found by scanning the live PLC (2026-10-03) and confirmed against the Epson RC+ jog panel:
  D100, D101  robot output words 0/1 (bits 512..543, e.g. D100.12/.13 = gripper_open/close outputs 524/525)
  D200, D201  robot input words 0/1 (bits 512..543), set by ladder in the existing robot-interface program
  D102/D103   X  [mm]   32-bit float, LOW word first
  D104/D105   Y  [mm]
  D106/D107   Z  [mm]
  D108/D109   U  [deg]
  D800..D807  identical copy of D102..D109

Delta AS: holding register n = Dn. Linux only ever writes the block listed in FREE_BLOCKS, and only when
cell_safety_block_start is set; everything else is read-only.
Pure Python, no ROS imports, so it can be unit-tested anywhere.

Robot I/O path (2026-10-07): the cell HMI copies PLC D200.. -> robot inputs 512.. and
robot outputs 512.. -> PLC D100.. over Modbus TCP. D100 is therefore the robot's output word 0, not a status word.
The Epson controller serves one Modbus client only (the HMI), so Linux reaches the robot via the PLC:
  Linux writes D300..D309 (register_map.encode_linux_block layout: heartbeat, state, ~state, ...)
  PLC POU CAM_SAFETY (plc/CAM_SAFETY_cell.st) -> D201.15 CAM_CLEAR (robot input 543)
                                                D201.10 CAM_ALIVE (robot input 538, toggles while healthy)
"""
import math
import struct

BLOCK_START, BLOCK_LEN = 100, 10
R_STATUS = 0
R_X, R_Y, R_Z, R_U = 2, 4, 6, 8

# D-register blocks confirmed free on 2026-10-07: no "V" in ISPSoft's Used Device Report and all zero live
# (so the HMI does not use them either). The bridge refuses to write anywhere else.
FREE_BLOCKS = [(300, 310)]


def is_free_block(start: int, length: int) -> bool:
    return any(lo <= start and start + length <= hi for lo, hi in FREE_BLOCKS)


def float_lo_hi(lo: int, hi: int) -> float:
    """32-bit IEEE float stored low word first (Delta AS default)."""
    return struct.unpack('>f', struct.pack('>HH', hi & 0xFFFF, lo & 0xFFFF))[0]


def float_to_lo_hi(v: float):
    hi, lo = struct.unpack('>HH', struct.pack('>f', v))
    return [lo, hi]


def decode_cell_block(regs):
    """regs = D100..D109 -> dict with x, y, z [mm], u [deg] and the raw status word."""
    f = [float_lo_hi(regs[i], regs[i + 1]) for i in (R_X, R_Y, R_Z, R_U)]
    return {'status': regs[R_STATUS], 'x_mm': f[0], 'y_mm': f[1], 'z_mm': f[2], 'u_deg': f[3]}


def ik_xyzu(x_mm, y_mm, z_mm, u_deg, L1=0.325, L2=0.275, hand=1, tool_mm=(0.0, 0.0)):
    """Epson SCARA tool pose -> URDF joints q = [J1 rad, J2 rad, J3 m, J4 rad].

    hand = +1 or -1 picks the elbow solution (sign of J2); Epson calls them righty/lefty.
    tool_mm = (X, Y) of the active Epson tool: the reported X/Y is that tool point, not the flange.
    Returns (q, reachable). Unreachable XY is clamped to the workspace boundary.
    Epson U = J1 + J2 + J4 and Z = J3 stroke (0 at top, negative down) for a T6.
    """
    cu, su = math.cos(math.radians(u_deg)), math.sin(math.radians(u_deg))
    x_mm -= cu * tool_mm[0] - su * tool_mm[1]          # tool point -> flange (tool rotates with U)
    y_mm -= su * tool_mm[0] + cu * tool_mm[1]
    x, y = x_mm / 1000.0, y_mm / 1000.0
    c2 = (x * x + y * y - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    reachable = -1.0 <= c2 <= 1.0
    t2 = math.copysign(math.acos(max(-1.0, min(1.0, c2))), hand)
    t1 = math.atan2(y, x) - math.atan2(L2 * math.sin(t2), L1 + L2 * math.cos(t2))
    t1 = math.atan2(math.sin(t1), math.cos(t1))
    t4 = math.radians(u_deg) - t1 - t2
    return [t1, t2, z_mm / 1000.0, t4], reachable
