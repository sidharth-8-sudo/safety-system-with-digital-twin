import math
from scara_plc_bridge import cell_layout as cl

# D100..D109 captured from the live cell PLC after a jog (Epson RC+ showed X 167.50, Y 295.30, Z -11.77, U 13.64)
LIVE = [33, 0, 32458, 17191, 42696, 17299, 24405, 49468, 13584, 16730]


def test_decode_live_capture():
    c = cl.decode_cell_block(LIVE)
    assert c['status'] == 33
    assert abs(c['x_mm'] - 167.495) < 1e-3 and abs(c['y_mm'] - 295.303) < 1e-3
    assert abs(c['z_mm'] + 11.773) < 1e-3 and abs(c['u_deg'] - 13.638) < 1e-3


def test_float_word_order_roundtrip():
    for v in (0.0, -11.772, 302.469, 1e-3, -359.99):
        assert abs(cl.float_lo_hi(*cl.float_to_lo_hi(v)) - v) < 1e-4 * max(1.0, abs(v))


def _fk(q, L1=0.325, L2=0.275):
    x = L1 * math.cos(q[0]) + L2 * math.cos(q[0] + q[1])
    y = L1 * math.sin(q[0]) + L2 * math.sin(q[0] + q[1])
    return x * 1000, y * 1000, q[2] * 1000, math.degrees(q[0] + q[1] + q[3])


def test_ik_roundtrip_both_elbows():
    for q in ([0.3, 1.2, -0.05, 0.4], [-1.0, -0.8, -0.18, -2.0], [2.0, 2.4, 0.0, 1.0]):
        x, y, z, u = _fk(q)
        hand = 1 if q[1] >= 0 else -1
        q2, ok = cl.ik_xyzu(x, y, z, u, hand=hand)
        assert ok
        assert all(abs(a - b) < 1e-6 for a, b in zip(q, q2))


def test_ik_unreachable_is_flagged_and_clamped():
    q, ok = cl.ik_xyzu(900.0, 0.0, 0.0, 0.0)
    assert not ok and abs(q[1]) < 1e-9 and abs(q[0]) < 1e-9


def test_only_confirmed_free_block_is_writable():
    from scara_plc_bridge import register_map as rm
    assert cl.is_free_block(300, rm.LINUX_BLOCK_LEN)              # D300..D309
    assert not cl.is_free_block(-1, rm.LINUX_BLOCK_LEN)           # default: never write
    assert not cl.is_free_block(301, rm.LINUX_BLOCK_LEN)          # would spill into D310
    for used in (0, 100, 200, 800):                                # D0.., robot I/O mirrors, position copy
        assert not cl.is_free_block(used, rm.LINUX_BLOCK_LEN)


def test_safety_block_matches_cam_safety_pou():
    """D300 heartbeat, D301 state, D302 = ~state: what CAM_SAFETY_cell.st checks."""
    from scara_plc_bridge import register_map as rm
    regs = rm.encode_linux_block(7, rm.GREEN, 1.5, 0, 0, 0.05, 1, 0)
    assert regs[0] == 7 and regs[1] == 1 and regs[2] == (1 ^ 0xFFFF)
    assert rm.encode_linux_block(8, 9, -1, 0, 0, -1, 0, 0)[1] == rm.FAULT   # junk state is sent as FAULT


def test_ik_matches_rc_plus_joint_display_with_tool1():
    # 2026-10-15: RC+ World (Tool 1) X 25.319 Y 302.270 Z -11.769 U 13.607, Hand Lefty
    #             RC+ Joint          J1 121.638 J2 -114.877 J3 -11.769 J4 6.845
    q, ok = cl.ik_xyzu(25.319, 302.270, -11.769, 13.607, hand=-1, tool_mm=(-76.720, 11.568))
    assert ok
    deg = [math.degrees(q[0]), math.degrees(q[1]), q[2] * 1000, math.degrees(q[3])]
    assert all(abs(a - b) < 0.01 for a, b in zip(deg, [121.638, -114.877, -11.769, 6.845]))
