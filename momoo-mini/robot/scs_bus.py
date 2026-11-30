"""
Minimal driver for Feetech SCS-series bus servos (SCS0009), half-duplex TTL at 1 Mbps.

Packet: FF FF ID LEN INSTR PARAMS... CHECKSUM   (CHECKSUM = ~(ID+LEN+INSTR+sum(PARAMS)) & 0xFF)
SCS servos store 16-bit values high byte first.
Registers used (SCS series memory table):
   5  ID            40 torque enable      42 goal position (+44 time, +46 speed)
  56  present position
"""
import struct
import time

import serial

PING, READ, WRITE, SYNC_WRITE = 0x01, 0x02, 0x03, 0x83
ADDR_ID, ADDR_LOCK, ADDR_TORQUE, ADDR_GOAL, ADDR_PRESENT = 5, 48, 40, 42, 56
BROADCAST = 0xFE


def checksum(body):
    return (~sum(body)) & 0xFF


def packet(sid, instr, params=b""):
    body = bytes([sid, len(params) + 2, instr]) + bytes(params)
    return b"\xff\xff" + body + bytes([checksum(body)])


class SCSBus:
    def __init__(self, port, baud=1_000_000, timeout=0.01):
        self.ser = serial.Serial(port, baud, timeout=timeout)
        self._sent = b""

    def _tx(self, pkt):
        self.ser.reset_input_buffer()
        self.ser.write(pkt)
        self.ser.flush()
        self._sent = pkt

    def _rx(self, n_params):
        """Read a status packet. Some adapters echo what we sent first, so we read enough
        bytes for echo + reply and take the first valid packet that isn't the echo."""
        need = 6 + n_params
        data = self.ser.read(need + len(self._sent))
        i = 0
        while True:
            i = data.find(b"\xff\xff", i)
            if i < 0 or len(data) - i < need:
                return None
            pk = data[i:i + need]
            if not self._sent.startswith(pk) and checksum(pk[2:-1]) == pk[-1]:
                return pk[5:5 + n_params]
            i += 2

    def ping(self, sid):
        self._tx(packet(sid, PING))
        return self._rx(0) is not None

    def write(self, sid, addr, data):
        self._tx(packet(sid, WRITE, bytes([addr]) + bytes(data)))
        self._rx(0)

    def read(self, sid, addr, n):
        self._tx(packet(sid, READ, bytes([addr, n])))
        return self._rx(n)

    def torque(self, sid, on):
        self.write(sid, ADDR_TORQUE, [1 if on else 0])

    def read_pos(self, sid):
        r = self.read(sid, ADDR_PRESENT, 2)
        return None if r is None else struct.unpack(">H", r)[0]

    def sync_goal(self, targets, move_time_ms=0, speed=0):
        """targets: {id: ticks}. One broadcast packet moves every servo at once."""
        params = bytearray([ADDR_GOAL, 6])
        for sid, pos in targets.items():
            pos = max(0, min(1023, int(round(pos))))
            params += bytes([sid]) + struct.pack(">HHH", pos, move_time_ms, speed)
        self._tx(packet(BROADCAST, SYNC_WRITE, params))

    def set_id(self, old, new):
        self.write(old, ADDR_LOCK, [0])
        self.write(old, ADDR_ID, [new])
        time.sleep(0.05)
        self.write(new, ADDR_LOCK, [1])

