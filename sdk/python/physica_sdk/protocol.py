# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Physica wire protocol v1 — Python implementation (mirror of physica_network/protocol.hpp).

Frame (little-endian): magic "PHY1" | version u8 | type u8 | flags u16 | seq u32 |
timestamp_ns u64 | payload_len u32 | payload | crc32 u32 (over everything before it).
"""

import enum
import struct
import zlib
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

MAGIC = b'PHY1'
VERSION = 1
HEADER = struct.Struct('<4sBBHIQI')  # 24 bytes
HEADER_SIZE = HEADER.size
CRC = struct.Struct('<I')
MAX_PAYLOAD = 4096
FLAG_ACK_REQUESTED = 0x0001


class MsgType(enum.IntEnum):
    HELLO = 1
    HELLO_ACK = 2
    HEARTBEAT = 3
    MOVE = 4
    STATUS_REQ = 5
    STATUS = 6
    ESTOP = 7
    ACK = 8
    NACK = 9
    TELEMETRY = 10
    ECHO = 11
    BYE = 12
    SET_MODE = 13


class NackCode(enum.IntEnum):
    BAD_FRAME = 1
    NO_SESSION = 2
    INVALID_VALUE = 3
    REJECTED = 4
    RATE_LIMITED = 5
    UNKNOWN_TYPE = 6
    UNAVAILABLE = 7


class Mode(enum.IntEnum):
    IDLE = 0
    MANUAL = 1
    AUTONOMOUS = 2
    EXTERNAL = 3


@dataclass
class Frame:
    type: MsgType
    seq: int = 0
    timestamp_ns: int = 0
    flags: int = 0
    payload: bytes = b''


def encode_frame(f: Frame) -> bytes:
    if len(f.payload) > MAX_PAYLOAD:
        raise ValueError('payload too large')
    head = HEADER.pack(MAGIC, VERSION, int(f.type), f.flags, f.seq & 0xFFFFFFFF,
                       f.timestamp_ns & 0xFFFFFFFFFFFFFFFF, len(f.payload))
    body = head + f.payload
    return body + CRC.pack(zlib.crc32(body) & 0xFFFFFFFF)


def _parse(buf: bytes) -> Tuple[Optional[Frame], int, bool]:
    """Parse the frame at buf[0:]. Returns (frame|None, bytes_consumed, corrupt)."""
    if len(buf) < HEADER_SIZE:
        return None, 0, False
    magic, ver, typ, flags, seq, ts, n = HEADER.unpack_from(buf)
    if magic != MAGIC:
        return None, 1, True
    if ver != VERSION or n > MAX_PAYLOAD or typ not in MsgType._value2member_map_:
        return None, 1, True
    total = HEADER_SIZE + n + CRC.size
    if len(buf) < total:
        return None, 0, False
    (crc,) = CRC.unpack_from(buf, HEADER_SIZE + n)
    if crc != zlib.crc32(buf[:HEADER_SIZE + n]) & 0xFFFFFFFF:
        return None, 1, True
    return Frame(MsgType(typ), seq, ts, flags, bytes(buf[HEADER_SIZE:HEADER_SIZE + n])), total, False


def decode_datagram(data: bytes) -> Optional[Frame]:
    f, used, _ = _parse(data)
    return f if f is not None and used == len(data) else None


class StreamDecoder:
    """Incremental TCP decoder with resynchronisation on the magic."""

    def __init__(self):
        self.buf = bytearray()
        self.corrupt = 0

    def feed(self, data: bytes) -> List[Frame]:
        self.buf += data
        out = []
        while True:
            idx = self.buf.find(MAGIC)
            if idx < 0:
                del self.buf[:max(0, len(self.buf) - 3)]
                return out
            if idx:
                del self.buf[:idx]
            f, used, corrupt = _parse(bytes(self.buf))
            if corrupt:
                self.corrupt += 1
                del self.buf[:1]
                continue
            if f is None:
                return out
            del self.buf[:used]
            out.append(f)


# ---- payloads ----------------------------------------------------------------------------
HELLO = struct.Struct('<HH32s')
HELLO_ACK = struct.Struct('<IHH')
MOVE = struct.Struct('<ddfB')
STATUS = struct.Struct('<BBBddddd')
ACK = struct.Struct('<IB')
NACK_HEAD = struct.Struct('<IBB')
TELEMETRY = struct.Struct('<IQdddddBBBf')


def pack_hello(name: str, udp_port: int = 0, version: int = 1) -> bytes:
    return HELLO.pack(version, udp_port, name.encode()[:32])


def pack_move(linear: float, angular: float, ttl_s: float = 0.5, priority: int = 0) -> bytes:
    return MOVE.pack(float(linear), float(angular), float(ttl_s), int(priority))


@dataclass
class HelloAck:
    session_id: int
    heartbeat_ms: int
    timeout_ms: int


@dataclass
class Status:
    control_mode: int
    safety_level: int
    estop_latched: bool
    x: float
    y: float
    theta: float
    linear: float
    angular: float


@dataclass
class Telemetry:
    session_id: int
    sequence: int
    x: float
    y: float
    theta: float
    linear: float
    angular: float
    control_mode: int
    safety_level: int
    estop_latched: bool
    min_obstacle: float
    received_monotonic_ns: int = field(default=0, compare=False)


@dataclass
class Nack:
    seq: int
    type: int
    code: NackCode
    message: str


def unpack_hello_ack(p: bytes) -> HelloAck:
    return HelloAck(*HELLO_ACK.unpack(p))


def unpack_status(p: bytes) -> Status:
    v = STATUS.unpack(p)
    return Status(v[0], v[1], bool(v[2]), *v[3:])


def unpack_telemetry(p: bytes) -> Telemetry:
    v = TELEMETRY.unpack(p)
    return Telemetry(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], bool(v[9]), v[10])


def unpack_ack(p: bytes) -> Tuple[int, int]:
    return ACK.unpack(p)


def unpack_nack(p: bytes) -> Nack:
    seq, typ, code = NACK_HEAD.unpack_from(p)
    return Nack(seq, typ, NackCode(code), p[NACK_HEAD.size:].decode(errors='replace'))
