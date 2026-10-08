"""Minimal, dependency-free Modbus TCP client (FC3 read holding, FC16 write multiple).

Kept deliberately small so its behaviour on timeouts/errors is fully visible: every failure
raises, the caller closes the socket and the PLC-side watchdog takes over.
(pymodbus can be used instead; its API changed across 3.x releases, which is why it is not used here.)
"""
import socket
import struct


class ModbusError(Exception):
    pass


class ModbusTcpClient:
    def __init__(self, host, port=502, unit_id=1, timeout=0.2):
        self.host, self.port, self.unit, self.timeout = host, port, unit_id, timeout
        self.sock = None
        self.tid = 0

    def connect(self):
        self.close()
        s = socket.create_connection((self.host, self.port), timeout=self.timeout)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(self.timeout)
        self.sock = s

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            finally:
                self.sock = None

    @property
    def connected(self):
        return self.sock is not None

    def _recv_exact(self, n):
        buf = b''
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ModbusError('connection closed by peer')
            buf += chunk
        return buf

    def _transact(self, pdu: bytes) -> bytes:
        if self.sock is None:
            raise ModbusError('not connected')
        self.tid = (self.tid + 1) & 0xFFFF
        self.sock.sendall(struct.pack('>HHHB', self.tid, 0, len(pdu) + 1, self.unit) + pdu)
        tid, proto, length, unit = struct.unpack('>HHHB', self._recv_exact(7))
        body = self._recv_exact(length - 1)
        if tid != self.tid or proto != 0:
            raise ModbusError(f'bad MBAP header tid={tid} expected {self.tid}')
        if body[0] & 0x80:
            raise ModbusError(f'exception response fc=0x{body[0]:02x} code={body[1]}')
        return body

    def read_holding_registers(self, address, count):
        body = self._transact(struct.pack('>BHH', 3, address, count))
        if body[0] != 3 or body[1] != 2 * count:
            raise ModbusError('malformed FC3 response')
        return list(struct.unpack('>' + 'H' * count, body[2:2 + 2 * count]))

    def write_registers(self, address, values):
        values = [int(v) & 0xFFFF for v in values]
        pdu = struct.pack('>BHHB', 16, address, len(values), 2 * len(values)) + \
            struct.pack('>' + 'H' * len(values), *values)
        body = self._transact(pdu)
        if body[0] != 16:
            raise ModbusError('malformed FC16 response')
