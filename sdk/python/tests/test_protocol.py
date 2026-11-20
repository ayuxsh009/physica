# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
import struct
import zlib

import pytest

from physica_sdk.protocol import (FLAG_ACK_REQUESTED, HEADER_SIZE, Frame, MsgType, StreamDecoder, TELEMETRY,
                                  decode_datagram, encode_frame, pack_hello, pack_move, unpack_nack,
                                  unpack_status, unpack_telemetry, STATUS, NACK_HEAD, HELLO, MOVE)

GOLDEN = '504859310104010007000000e80300000000000015000000000000000000e03f000000000000d0bf0000003f032af73ca1'


def test_golden_frame_matches_cpp_gateway():
    b = encode_frame(Frame(MsgType.MOVE, 7, 1000, FLAG_ACK_REQUESTED, pack_move(0.5, -0.25, 0.5, 3)))
    assert b.hex() == GOLDEN  # also asserted in physica_network/test/test_codec.cpp


def test_payload_sizes_match_cpp():
    assert HEADER_SIZE == 24
    assert (HELLO.size, MOVE.size, STATUS.size, TELEMETRY.size) == (36, 21, 43, 59)


def test_crc_is_zlib_crc32():
    assert zlib.crc32(b'123456789') == 0xCBF43926


def test_roundtrip_and_corruption():
    b = encode_frame(Frame(MsgType.ECHO, 3, 5, 0, b'abc'))
    f = decode_datagram(b)
    assert f.type == MsgType.ECHO and f.seq == 3 and f.payload == b'abc'
    for i in range(len(b)):
        c = bytearray(b)
        c[i] ^= 0x40
        assert decode_datagram(bytes(c)) is None


def test_stream_resync():
    d = StreamDecoder()
    good = encode_frame(Frame(MsgType.HEARTBEAT, 2))
    bad = bytearray(encode_frame(Frame(MsgType.HEARTBEAT, 1, payload=b'xyz')))
    bad[HEADER_SIZE] ^= 0xFF
    frames = []
    stream = b'junkPHY' + bytes(bad) + good
    for i in range(len(stream)):
        frames += d.feed(stream[i:i + 1])
    assert [f.seq for f in frames] == [2]
    assert d.corrupt >= 1


def test_payload_helpers():
    assert len(pack_hello('x' * 50, 1234)) == 36
    t = unpack_telemetry(TELEMETRY.pack(1, 2, 1.0, 2.0, 3.0, 4.0, 5.0, 3, 1, 1, 0.5))
    assert t.estop_latched is True and t.control_mode == 3 and t.min_obstacle == pytest.approx(0.5)
    s = unpack_status(STATUS.pack(2, 0, 0, 1, 2, 3, 4, 5))
    assert s.control_mode == 2 and s.angular == 5
    n = unpack_nack(NACK_HEAD.pack(9, 4, 5) + b'slow')
    assert n.code.name == 'RATE_LIMITED' and n.message == 'slow'


def test_oversize_payload_rejected():
    with pytest.raises(ValueError):
        encode_frame(Frame(MsgType.ECHO, payload=b'x' * 5000))
