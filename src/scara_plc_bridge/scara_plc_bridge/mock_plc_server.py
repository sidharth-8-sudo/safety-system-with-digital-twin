"""Mock PLC + robot for bench testing without hardware (Modbus TCP server, no ROS needed).

It reproduces, in Python, exactly the PLC-side logic of plc/FB_RosSafetyLink.st:
  * heartbeat watchdog on the Linux block  -> link lost => FAULT
  * state / state_inv integrity check       -> mismatch  => FAULT
  * speed arbitration: speed = MIN(windows_speed, limit[state])
  * RED / FAULT => pause request (existing stop routine), optional latch + manual reset
and simulates a SCARA doing a pick-and-place cycle whose progress rate is scaled by the
applied speed, so you can SEE the effect in RViz / Gazebo.

Run:  ros2 run scara_plc_bridge mock_plc --port 5020
      (or python3 mock_plc_server.py --port 5020)
Reset a latched fault: send the line 'reset' on stdin.
"""
import argparse
import math
import socketserver
import struct
import sys
import threading
import time

try:
    from . import register_map as rm
except ImportError:  # executed as a plain script
    import register_map as rm  # type: ignore

REGS = [0] * 200
LOCK = threading.Lock()


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        sock = self.request
        while True:
            try:
                hdr = self._recv(sock, 7)
            except ConnectionError:
                return
            tid, proto, length, unit = struct.unpack('>HHHB', hdr)
            pdu = self._recv(sock, length - 1)
            fc = pdu[0]
            with LOCK:
                if fc == 3:
                    addr, cnt = struct.unpack('>HH', pdu[1:5])
                    if addr + cnt > len(REGS):
                        resp = bytes([0x83, 2])
                    else:
                        resp = struct.pack('>BB', 3, 2 * cnt) + struct.pack('>' + 'H' * cnt, *REGS[addr:addr + cnt])
                elif fc == 16:
                    addr, cnt, _bc = struct.unpack('>HHB', pdu[1:6])
                    vals = struct.unpack('>' + 'H' * cnt, pdu[6:6 + 2 * cnt])
                    # Ownership enforcement, as a real PLC should do it: Linux may only write 0..9
                    if addr < rm.LINUX_BLOCK_START or addr + cnt > rm.LINUX_BLOCK_START + rm.LINUX_BLOCK_LEN:
                        resp = bytes([0x90, 2])     # illegal data address
                    else:
                        REGS[addr:addr + cnt] = vals
                        resp = struct.pack('>BHH', 16, addr, cnt)
                elif fc == 6:
                    resp = bytes([0x86, 1])         # single-register writes not allowed on this interface
                else:
                    resp = bytes([fc | 0x80, 1])
            sock.sendall(struct.pack('>HHHB', tid, 0, len(resp) + 1, unit) + resp)

    @staticmethod
    def _recv(sock, n):
        b = b''
        while len(b) < n:
            c = sock.recv(n - len(b))
            if not c:
                raise ConnectionError
            b += c
        return b


class PlcLogic:
    SPEED_LIMIT = {rm.GREEN: 100, rm.YELLOW: 30, rm.RED: 0, rm.FAULT: 0}

    def __init__(self, windows_speed=100, watchdog_s=0.5, latch=False, cycle_s=0.01):
        self.windows_speed = windows_speed
        self.watchdog_s, self.latch, self.cycle_s = watchdog_s, latch, cycle_s
        self.last_hb, self.hb_t = None, time.monotonic()
        self.fault_latched = False
        self.plc_hb = 0
        self.phase = 0.0
        self.pos_seq = 0
        self.reset_request = False

    @staticmethod
    def trajectory(phase):
        """Simple pick-place loop in joint space: (J1, J2, J3, J4)."""
        s = 0.5 - 0.5 * math.cos(2 * math.pi * phase)          # 0..1..0
        z = -0.15 * max(0.0, math.sin(4 * math.pi * phase)) ** 4   # dips at both ends
        return [math.radians(-60 + 120 * s), math.radians(70 - 50 * s), z, math.radians(-90 + 180 * s)]

    def step(self):
        now = time.monotonic()
        with LOCK:
            lin = REGS[rm.LINUX_BLOCK_START:rm.LINUX_BLOCK_START + rm.LINUX_BLOCK_LEN]
        dec = rm.decode_linux_block(lin)
        if dec['heartbeat'] != self.last_hb:
            self.last_hb, self.hb_t = dec['heartbeat'], now
        link_ok = (now - self.hb_t) <= self.watchdog_s and self.last_hb is not None
        state = dec['state'] if (link_ok and dec['valid']) else rm.FAULT

        if self.latch and state in (rm.RED, rm.FAULT):
            self.fault_latched = True
        if self.fault_latched and self.reset_request and state in (rm.GREEN, rm.YELLOW):
            self.fault_latched = False
        self.reset_request = False
        applied = rm.RED if (self.fault_latched and state not in (rm.FAULT,)) else state

        speed = min(self.windows_speed, self.SPEED_LIMIT[applied])
        paused = speed == 0
        # robot motion: phase advances proportionally to speed (one full cycle = 4 s at 100 %)
        self.phase = (self.phase + self.cycle_s * speed / 100.0 / 4.0) % 1.0
        q = self.trajectory(self.phase)
        self.plc_hb = (self.plc_hb + 1) & 0xFFFF
        self.pos_seq = (self.pos_seq + 1) & 0xFFFF
        bits = (0 if paused else rm.B_RUNNING) | (rm.B_PAUSED if paused else 0) | \
               (rm.B_ROS_LINK_OK if link_ok else 0) | (rm.B_FAULT_LATCHED if self.fault_latched else 0)
        out = [0] * rm.PLC_BLOCK_LEN
        out[rm.P_HEARTBEAT], out[rm.P_STATE_APPLIED], out[rm.P_SPEED_PCT] = self.plc_hb, applied, speed
        out[rm.P_STATUS_BITS], out[rm.P_MODE] = bits, 1
        out[rm.P_J1:rm.P_J1 + 8] = rm.encode_joints(q)
        out[rm.P_POS_SEQ] = self.pos_seq
        with LOCK:
            REGS[rm.PLC_BLOCK_START:rm.PLC_BLOCK_START + rm.PLC_BLOCK_LEN] = out
        return applied, speed, link_ok


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=5020)
    ap.add_argument('--windows-speed', type=int, default=100, help='speed the "Windows program" requests [%%]')
    ap.add_argument('--watchdog', type=float, default=0.5)
    ap.add_argument('--latch', action='store_true', help='latch RED/FAULT until "reset" is typed')
    ap.add_argument('--quiet', action='store_true')
    a = ap.parse_args(argv if argv is not None else [x for x in sys.argv[1:] if not x.startswith('--ros-args')])

    socketserver.ThreadingTCPServer.allow_reuse_address = True
    srv = socketserver.ThreadingTCPServer((a.host, a.port), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    logic = PlcLogic(a.windows_speed, a.watchdog, a.latch)

    def stdin_reader():
        for line in sys.stdin:
            if line.strip() == 'reset':
                logic.reset_request = True
    threading.Thread(target=stdin_reader, daemon=True).start()

    print(f'mock PLC listening on {a.host}:{a.port} (windows speed {a.windows_speed}%, latch={a.latch})')
    last_print, last = 0.0, None
    try:
        while True:
            applied, speed, link = logic.step()
            if not a.quiet and ((applied, speed, link) != last or time.monotonic() - last_print > 2):
                print(f'[PLC] link_ok={link} applied_state={applied} speed={speed}% latched={logic.fault_latched}')
                last_print, last = time.monotonic(), (applied, speed, link)
            time.sleep(logic.cycle_s)
    except KeyboardInterrupt:
        srv.shutdown()


if __name__ == '__main__':
    main()
