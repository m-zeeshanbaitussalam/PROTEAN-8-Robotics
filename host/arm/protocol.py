"""Messages between the PC and the STM32.

The same format is written in C++ in firmware/core/protocol.hpp; change both
together.

Frame on the wire (little-endian):

    0xA5 0x5A | type u8 | seq u8 | length u16 | payload | crc16 u16

The CRC is CRC-16/CCITT-FALSE (poly 0x1021, start 0xFFFF) over type, seq,
length and payload. Joint angles travel as int32 in microradians.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum, IntFlag

SYNC = b"\xA5\x5A"
MAX_PAYLOAD = 1024
MAX_POINTS_PER_FRAME = 24  # 24 points x 32 bytes = 768 bytes


class Msg(IntEnum):
    # PC -> STM32
    PING = 0x01
    ENABLE = 0x02
    DISABLE = 0x03
    HOME = 0x04  # payload: u8 joint mask (bit 0 = J1 ... bit 7 = C)
    POINTS = 0x05  # payload: u8 count, then count x 8 x int32 urad (J1..J6, B, C)
    STOP = 0x06  # controlled stop: drop queued points, hold position
    CLEAR_FAULT = 0x07
    GRIPPER = 0x08  # payload: u8 0 = open, 1 = close
    # STM32 -> PC
    ACK = 0x81  # payload: u8 type acknowledged, u8 result
    STATUS = 0x82


class Result(IntEnum):
    OK = 0
    BAD_STATE = 1  # not allowed in the current state (e.g. move before homing)
    BAD_PAYLOAD = 2
    BUFFER_FULL = 3
    LIMIT = 4  # a point is outside the joint limits


class State(IntEnum):
    BOOT = 0
    DISABLED = 1
    ENABLING = 2
    READY = 3
    MOVING = 4
    FAULT = 5


class Fault(IntFlag):
    NONE = 0
    ESTOP = 1 << 0
    DRIVE = 1 << 1
    CAN_TIMEOUT = 1 << 2
    ENCODER = 1 << 3
    LIMIT = 1 << 4
    FOLLOWING = 1 << 5
    UNDERRUN = 1 << 6
    HOST_TIMEOUT = 1 << 7
    MOTOR_POWER = 1 << 8
    BUS_VOLTAGE = 1 << 9  # 48 V bus outside its window


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(msg_type: int, payload: bytes = b"", seq: int = 0) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    body = struct.pack("<BBH", msg_type, seq & 0xFF, len(payload)) + payload
    return SYNC + body + struct.pack("<H", crc16(body))


def points_payload(points_rad) -> bytes:
    """Payload for Msg.POINTS from up to 24 rows of 8 axis angles (rad)."""
    if not 1 <= len(points_rad) <= MAX_POINTS_PER_FRAME:
        raise ValueError("send 1 to 24 points per frame")
    out = bytearray([len(points_rad)])
    for q in points_rad:
        out += struct.pack("<8i", *(int(round(v * 1e6)) for v in q))
    return bytes(out)


@dataclass
class Status:
    state: State
    faults: Fault
    buffer_free: int
    homed_mask: int
    inputs: int  # bit 0 e-stop pressed, bit 1 motor power on
    drive_fault_mask: int  # bit per axis: that joint drive reports a fault
    measured: tuple  # 8 axis angles (rad) from the output encoders
    commanded: tuple  # 8 axis angles (rad) last sent to the drives
    current: tuple  # 8 motor q-axis currents (A, peak-amplitude convention)
    winding_temp: tuple  # 8 winding temperatures (deg C)

    STRUCT = struct.Struct("<BHHBBB8i8i8h8b")

    @classmethod
    def from_payload(cls, payload: bytes) -> "Status":
        v = cls.STRUCT.unpack(payload)
        return cls(
            State(v[0]),
            Fault(v[1]),
            v[2],
            v[3],
            v[4],
            v[5],
            tuple(x * 1e-6 for x in v[6:14]),
            tuple(x * 1e-6 for x in v[14:22]),
            tuple(x * 0.01 for x in v[22:30]),
            tuple(v[30:38]),
        )


class Parser:
    """Turns a byte stream into (type, seq, payload) tuples, dropping bad frames."""

    def __init__(self):
        self._buf = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes):
        self._buf += data
        frames = []
        while True:
            start = self._buf.find(SYNC)
            if start < 0:
                del self._buf[:-1]  # keep a possible first sync byte
                return frames
            del self._buf[:start]
            if len(self._buf) < 6:
                return frames
            msg_type, seq, length = struct.unpack_from("<BBH", self._buf, 2)
            if length > MAX_PAYLOAD:
                del self._buf[:2]
                continue
            total = 2 + 4 + length + 2
            if len(self._buf) < total:
                return frames
            body = bytes(self._buf[2 : 6 + length])
            (crc,) = struct.unpack_from("<H", self._buf, 6 + length)
            if crc == crc16(body):
                frames.append((msg_type, seq, body[4:]))
                del self._buf[:total]
            else:
                self.crc_errors += 1
                del self._buf[:2]
