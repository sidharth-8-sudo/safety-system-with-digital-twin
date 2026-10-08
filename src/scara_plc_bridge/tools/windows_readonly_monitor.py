"""Optional, READ-ONLY view of the safety link for the Windows PC (python 3, no dependencies).

The existing Windows speed program does not need any change. If an operator display of the
camera-based safety state is wanted on Windows, read the PLC block (FC3) - never write.
  python windows_readonly_monitor.py 192.168.1.5
"""
import socket, struct, sys, time

host = sys.argv[1] if len(sys.argv) > 1 else '192.168.1.5'
NAMES = {0: 'FAULT', 1: 'GREEN', 2: 'YELLOW', 3: 'RED'}


def read(sock, tid, addr, cnt):
    sock.sendall(struct.pack('>HHHBBHH', tid, 0, 6, 1, 3, addr, cnt))
    hdr = sock.recv(7)
    body = sock.recv(struct.unpack('>HHHB', hdr)[2] - 1)
    return struct.unpack('>' + 'H' * cnt, body[2:2 + 2 * cnt])


with socket.create_connection((host, 502), timeout=1.0) as s:
    tid = 0
    while True:
        tid = (tid + 1) & 0xFFFF
        lin = read(s, tid, 0, 10)
        plc = read(s, tid, 100, 16)
        print(f"ROS request={NAMES.get(lin[1], '?'):6s} d_min={lin[3]} mm | PLC applied={NAMES.get(plc[1], '?'):6s} "
              f"speed={plc[2]}% link_ok={bool(plc[3] & 16)}", end='\r')
        time.sleep(0.2)
