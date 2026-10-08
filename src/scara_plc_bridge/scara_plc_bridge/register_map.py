"""Modbus holding-register contract between the Linux safety monitor and the PLC.

Ownership is the main conflict-prevention rule:
  * 0..9     LINUX block   - written ONLY by the Linux plc_bridge, read by the PLC
  * 50..59   WINDOWS block - reserved for the existing Windows program (unchanged; shown for completeness)
  * 100..115 PLC block     - written ONLY by the PLC, read by Linux (and optionally by Windows)
Linux never writes speed or motion values. It writes a REQUEST (safety state); the PLC
program decides the speed/stop reaction and remains the only writer to the robot.

Encoding notes
  * State 0 = FAULT. A register that was never written, was reset or was zeroed by a PLC
    restart therefore reads as FAULT (fail-safe default).
  * state_inv = (~state) & 0xFFFF lets the PLC detect a corrupted / half-written block.
  * 32-bit values are signed, HIGH word first (big-endian word order). Check your PLC:
    Siemens = high word first; many Schneider/CODESYS defaults = low word first.
"""
import math

LINUX_BLOCK_START, LINUX_BLOCK_LEN = 0, 10
WINDOWS_BLOCK_START, WINDOWS_BLOCK_LEN = 50, 10
PLC_BLOCK_START, PLC_BLOCK_LEN = 100, 16

# Linux -> PLC (offsets inside LINUX block)
L_HEARTBEAT, L_STATE, L_STATE_INV, L_MIN_DIST_MM, L_NUM_PERSONS, L_HEALTH, L_AGE_MS, L_ZONE_LEVEL, \
    L_NUM_OBJECTS, L_RESERVED = range(10)

# PLC -> Linux (offsets inside PLC block)
P_HEARTBEAT, P_STATE_APPLIED, P_SPEED_PCT, P_STATUS_BITS, P_MODE = range(5)
P_J1, P_J2, P_J3, P_J4 = 5, 7, 9, 11          # int32 each (2 registers)
P_POS_SEQ = 13
P_RESERVED = (14, 15)

# status bits
B_RUNNING, B_PAUSED, B_SAFEGUARD_OPEN, B_ESTOP, B_ROS_LINK_OK, B_FAULT_LATCHED = (1 << i for i in range(6))

FAULT, GREEN, YELLOW, RED = 0, 1, 2, 3
NO_DISTANCE = 0xFFFF


def u16(v: int) -> int:
    return int(v) & 0xFFFF


def clamp_u16(v) -> int:
    return int(max(0, min(0xFFFF, round(v))))


def encode_linux_block(heartbeat, state, min_dist_m, n_persons, health, age_s, zone_level, n_objects):
    if state not in (FAULT, GREEN, YELLOW, RED):
        state = FAULT
    regs = [0] * LINUX_BLOCK_LEN
    regs[L_HEARTBEAT] = u16(heartbeat)
    regs[L_STATE] = state
    regs[L_STATE_INV] = (~state) & 0xFFFF
    regs[L_MIN_DIST_MM] = NO_DISTANCE if min_dist_m is None or min_dist_m < 0 else clamp_u16(min_dist_m * 1000)
    regs[L_NUM_PERSONS] = clamp_u16(n_persons)
    regs[L_HEALTH] = u16(health)
    regs[L_AGE_MS] = NO_DISTANCE if age_s is None or age_s < 0 else clamp_u16(age_s * 1000)
    regs[L_ZONE_LEVEL] = clamp_u16(zone_level)
    regs[L_NUM_OBJECTS] = clamp_u16(n_objects)
    return regs


def decode_linux_block(regs):
    """Used by the mock PLC and the Windows read-only monitor; mirrors the PLC function block."""
    state, inv = regs[L_STATE], regs[L_STATE_INV]
    valid = state <= RED and inv == ((~state) & 0xFFFF)
    return {'heartbeat': regs[L_HEARTBEAT], 'state': state if valid else FAULT, 'valid': valid,
            'min_dist_mm': regs[L_MIN_DIST_MM], 'health': regs[L_HEALTH]}


def to_i32_words(v: int):
    v = int(v) & 0xFFFFFFFF
    return [(v >> 16) & 0xFFFF, v & 0xFFFF]


def from_i32_words(hi: int, lo: int) -> int:
    v = ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)
    return v - (1 << 32) if v & 0x80000000 else v


def encode_joints(q):
    """q = [rad, rad, m, rad] -> 8 registers: millidegrees, micrometres, millidegrees."""
    vals = [math.degrees(q[0]) * 1000, math.degrees(q[1]) * 1000, q[2] * 1e6, math.degrees(q[3]) * 1000]
    out = []
    for v in vals:
        out += to_i32_words(round(v))
    return out


def decode_plc_block(regs):
    j = [from_i32_words(regs[i], regs[i + 1]) for i in (P_J1, P_J2, P_J3, P_J4)]
    bits = regs[P_STATUS_BITS]
    return {
        'heartbeat': regs[P_HEARTBEAT],
        'state_applied': regs[P_STATE_APPLIED],
        'speed_pct': regs[P_SPEED_PCT],
        'running': bool(bits & B_RUNNING), 'paused': bool(bits & B_PAUSED),
        'safeguard_open': bool(bits & B_SAFEGUARD_OPEN), 'estop': bool(bits & B_ESTOP),
        'ros_link_ok': bool(bits & B_ROS_LINK_OK), 'fault_latched': bool(bits & B_FAULT_LATCHED),
        'mode': regs[P_MODE],
        'joints': [math.radians(j[0] / 1000.0), math.radians(j[1] / 1000.0), j[2] / 1e6, math.radians(j[3] / 1000.0)],
        'pos_seq': regs[P_POS_SEQ],
    }
