import math
import threading
import time
import socketserver
import pytest
from scara_plc_bridge import register_map as rm
from scara_plc_bridge import mock_plc_server as mock
from scara_plc_bridge.modbus_lite import ModbusTcpClient, ModbusError


def test_encode_fail_safe_defaults():
    regs = rm.encode_linux_block(5, 7, -1, 0, 0, -1, 0, 0)     # invalid state -> FAULT
    assert regs[rm.L_STATE] == rm.FAULT and regs[rm.L_STATE_INV] == 0xFFFF
    assert regs[rm.L_MIN_DIST_MM] == rm.NO_DISTANCE
    assert rm.decode_linux_block([0] * 10)['state'] == rm.FAULT   # zeroed registers read as FAULT
    bad = rm.encode_linux_block(1, rm.GREEN, 1.0, 0, 0, 0, 0, 0)
    bad[rm.L_STATE_INV] ^= 1                                       # corrupted complement
    assert rm.decode_linux_block(bad)['state'] == rm.FAULT


def test_joint_roundtrip_negative_values():
    q = [math.radians(-131.5), math.radians(149.9), -0.1987, math.radians(-359.0)]
    regs = [0] * rm.PLC_BLOCK_LEN
    regs[rm.P_J1:rm.P_J1 + 8] = rm.encode_joints(q)
    d = rm.decode_plc_block(regs)['joints']
    assert all(abs(a - b) < 1e-5 for a, b in zip(d, q))


@pytest.fixture(scope='module')
def plc():
    socketserver.ThreadingTCPServer.allow_reuse_address = True
    srv = socketserver.ThreadingTCPServer(('127.0.0.1', 0), mock.Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    logic = mock.PlcLogic(windows_speed=80, watchdog_s=0.3)
    stop = threading.Event()

    def loop():
        while not stop.is_set():
            logic.step(); time.sleep(0.01)
    threading.Thread(target=loop, daemon=True).start()
    yield srv.server_address[1], logic
    stop.set(); srv.shutdown()


def run_bridge(cli, state, seconds, hb0=0):
    hb, t_end, last = hb0, time.time() + seconds, None
    while time.time() < t_end:
        hb += 1
        cli.write_registers(rm.LINUX_BLOCK_START, rm.encode_linux_block(hb, state, 1.2, 1, 0, 0.1, state, 0))
        last = rm.decode_plc_block(cli.read_holding_registers(rm.PLC_BLOCK_START, rm.PLC_BLOCK_LEN))
        time.sleep(0.05)
    return hb, last


def test_end_to_end_states_and_watchdog(plc):
    port, logic = plc
    cli = ModbusTcpClient('127.0.0.1', port, timeout=0.5)
    cli.connect()
    hb, s = run_bridge(cli, rm.GREEN, 0.4)
    assert s['state_applied'] == rm.GREEN and s['speed_pct'] == 80 and s['ros_link_ok']   # MIN(windows 80, 100)
    hb, s = run_bridge(cli, rm.YELLOW, 0.3, hb)
    assert s['state_applied'] == rm.YELLOW and s['speed_pct'] == 30
    hb, s = run_bridge(cli, rm.RED, 0.3, hb)
    assert s['speed_pct'] == 0 and s['paused']
    j_before = rm.decode_plc_block(cli.read_holding_registers(100, 16))['joints']
    time.sleep(0.2)
    assert rm.decode_plc_block(cli.read_holding_registers(100, 16))['joints'] == j_before   # robot stopped
    hb, s = run_bridge(cli, rm.GREEN, 0.3, hb)
    assert s['speed_pct'] == 80
    # Linux process "hangs": heartbeat stops changing -> PLC watchdog -> FAULT, speed 0
    time.sleep(0.5)
    s = rm.decode_plc_block(cli.read_holding_registers(100, 16))
    assert s['state_applied'] == rm.FAULT and s['speed_pct'] == 0 and not s['ros_link_ok']
    cli.close()


def test_ownership_enforced(plc):
    port, _ = plc
    cli = ModbusTcpClient('127.0.0.1', port, timeout=0.5)
    cli.connect()
    with pytest.raises(ModbusError):
        cli.write_registers(rm.PLC_BLOCK_START, [123])          # Linux may not write the PLC block
    cli.close()
