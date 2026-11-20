# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Client behaviour against a minimal in-process fake gateway (no ROS)."""

import socket
import threading
import time

import pytest

from physica_sdk import CommandRejected, Mode, PhysicaClient
from physica_sdk.protocol import (ACK, HELLO, HELLO_ACK, MOVE, NACK_HEAD, STATUS, TELEMETRY, Frame, MsgType,
                                  StreamDecoder, encode_frame)


class FakeGateway:

    def __init__(self, reject_mode=False):
        self.srv = socket.socket()
        self.srv.bind(('127.0.0.1', 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        self.moves, self.types = [], []
        self.reject_mode = reject_mode
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        conn, _ = self.srv.accept()
        d = StreamDecoder()
        seq = 0
        udp_port = 0
        while True:
            data = conn.recv(4096)
            if not data:
                return
            for f in d.feed(data):
                self.types.append(f.type)
                seq += 1
                if f.type == MsgType.HELLO:
                    udp_port = HELLO.unpack(f.payload)[1]
                    conn.sendall(encode_frame(Frame(MsgType.HELLO_ACK, seq, payload=HELLO_ACK.pack(7, 100, 2000))))
                    if udp_port:
                        self.udp.sendto(encode_frame(Frame(MsgType.TELEMETRY, 1, payload=TELEMETRY.pack(
                            7, 1, 1.5, 0, 0, 0, 0, 3, 0, 0, 1.0))), ('127.0.0.1', udp_port))
                elif f.type == MsgType.MOVE:
                    self.moves.append(MOVE.unpack(f.payload))
                    if f.flags & 1:
                        conn.sendall(encode_frame(Frame(MsgType.ACK, seq, payload=ACK.pack(f.seq, 4))))
                elif f.type == MsgType.SET_MODE:
                    if self.reject_mode:
                        conn.sendall(encode_frame(Frame(MsgType.NACK, seq, payload=NACK_HEAD.pack(f.seq, 13, 4) + b'no')))
                    else:
                        conn.sendall(encode_frame(Frame(MsgType.ACK, seq, payload=ACK.pack(f.seq, 13))))
                elif f.type == MsgType.STATUS_REQ:
                    conn.sendall(encode_frame(Frame(MsgType.STATUS, seq, payload=STATUS.pack(3, 0, 0, 1, 2, 3, 0, 0))))
                elif f.type == MsgType.ECHO:
                    conn.sendall(encode_frame(Frame(MsgType.ECHO, f.seq, payload=f.payload)))
                elif f.type == MsgType.BYE:
                    conn.close()
                    return


def test_session_move_status_echo_telemetry():
    gw = FakeGateway()
    with PhysicaClient('127.0.0.1', gw.port, name='t') as c:
        assert c.session_id == 7
        c.set_mode(Mode.EXTERNAL)
        c.move(0.2, -0.1, wait_ack=True)
        c.move(0.3, 0.0)
        assert c.status().control_mode == 3
        assert 0 < c.echo(b'hi') < 1.0
        deadline = time.time() + 2
        while c.latest_telemetry() is None and time.time() < deadline:
            time.sleep(0.01)
        assert c.latest_telemetry().x == pytest.approx(1.5)
        time.sleep(0.25)  # at least one heartbeat at 100 ms
    time.sleep(0.1)
    assert gw.moves[0][:2] == pytest.approx((0.2, -0.1))
    assert MsgType.HEARTBEAT in gw.types
    assert gw.types[-1] == MsgType.BYE


def test_nack_raises():
    gw = FakeGateway(reject_mode=True)
    with PhysicaClient('127.0.0.1', gw.port, telemetry=False) as c:
        with pytest.raises(CommandRejected) as e:
            c.set_mode(Mode.EXTERNAL)
        assert e.value.nack.code.name == 'REJECTED'
