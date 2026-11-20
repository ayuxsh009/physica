# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Blocking-call client for the Physica network gateway (no ROS required).

    with PhysicaClient('127.0.0.1', 7400, name='demo') as c:
        c.set_mode(Mode.EXTERNAL)
        c.move(0.2, 0.0)
        print(c.latest_telemetry())

A background thread sends HEARTBEATs (every heartbeat_ms from HELLO_ACK) and reads replies;
another receives UDP telemetry. If this process stops sending for timeout_ms (2 s default),
the gateway stops the robot and closes the session.
"""

import socket
import threading
import time
from typing import Callable, Dict, List, Optional

from physica_sdk.protocol import (FLAG_ACK_REQUESTED, Frame, Mode, MsgType, Nack, Status, StreamDecoder,
                                  Telemetry, decode_datagram, encode_frame, pack_hello, pack_move,
                                  unpack_hello_ack, unpack_nack, unpack_status, unpack_telemetry)


class PhysicaError(RuntimeError):
    pass


class CommandRejected(PhysicaError):

    def __init__(self, nack: Nack):
        super().__init__(f'{nack.code.name}: {nack.message}')
        self.nack = nack


class PhysicaClient:

    def __init__(self, host: str = '127.0.0.1', port: int = 7400, name: str = 'physica_sdk',
                 telemetry: bool = True, timeout: float = 3.0, heartbeat: bool = True):
        self.host, self.port, self.name = host, port, name
        self.timeout = timeout
        self._seq = 0
        self._lock = threading.Lock()
        self._pending: Dict[int, dict] = {}  # seq -> {'event', 'frame'}
        self._status_waiters: List[dict] = []
        self._telemetry: Optional[Telemetry] = None
        self._telemetry_count = 0
        self._telemetry_cb: Optional[Callable[[Telemetry], None]] = None
        self._closed = threading.Event()
        self._heartbeat_enabled = heartbeat
        self.nacks: List[Nack] = []

        self._udp = None
        udp_port = 0
        if telemetry:
            self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._udp.bind(('127.0.0.1' if host in ('127.0.0.1', 'localhost') else '0.0.0.0', 0))
            self._udp.settimeout(0.2)
            udp_port = self._udp.getsockname()[1]

        self._sock = socket.create_connection((host, port), timeout=timeout)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._sock.settimeout(0.2)
        self._decoder = StreamDecoder()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()
        if self._udp:
            threading.Thread(target=self._udp_loop, daemon=True).start()

        ack = self._request(MsgType.HELLO, pack_hello(name, udp_port))
        if ack.type != MsgType.HELLO_ACK:
            raise PhysicaError(f'unexpected reply to HELLO: {ack.type.name}')
        info = unpack_hello_ack(ack.payload)
        self.session_id = info.session_id
        self.heartbeat_s = info.heartbeat_ms / 1000.0
        self.session_timeout_s = info.timeout_ms / 1000.0
        threading.Thread(target=self._heartbeat_loop, daemon=True).start()

    # ---- context manager ------------------------------------------------------------------
    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # ---- public API -----------------------------------------------------------------------
    def move(self, linear: float, angular: float, ttl_s: float = 0.5, priority: int = 0,
             wait_ack: bool = False) -> None:
        """Send a velocity command (m/s, rad/s). Commands expire after ttl_s: stream them at
        >= 1/ttl_s Hz for continuous motion."""
        payload = pack_move(linear, angular, ttl_s, priority)
        if wait_ack:
            self._expect_ack(self._request(MsgType.MOVE, payload, flags=FLAG_ACK_REQUESTED))
        else:
            self._send(MsgType.MOVE, payload)

    def stop(self, priority: int = 0) -> None:
        """Command zero velocity. Uses normal priority so the next move() is accepted
        immediately (a high-priority zero would block lower-priority commands for its TTL)."""
        self.move(0.0, 0.0, ttl_s=0.5, priority=priority)

    def set_mode(self, mode: Mode) -> None:
        self._expect_ack(self._request(MsgType.SET_MODE, bytes([int(mode)])))

    def estop(self, reason: str = 'sdk') -> None:
        self._expect_ack(self._request(MsgType.ESTOP, reason.encode()[:200]))

    def status(self) -> Status:
        waiter = {'event': threading.Event(), 'frame': None}
        with self._lock:
            self._status_waiters.append(waiter)
        self._send(MsgType.STATUS_REQ, b'')
        if not waiter['event'].wait(self.timeout):
            raise PhysicaError('STATUS timeout')
        return unpack_status(waiter['frame'].payload)

    def echo(self, payload: bytes = b'ping') -> float:
        """Round-trip time in seconds (TCP, through the gateway's network thread)."""
        t0 = time.perf_counter()
        r = self._request(MsgType.ECHO, payload)
        rtt = time.perf_counter() - t0
        if r.payload != payload:
            raise PhysicaError('ECHO payload mismatch')
        return rtt

    def latest_telemetry(self) -> Optional[Telemetry]:
        with self._lock:
            return self._telemetry

    @property
    def telemetry_count(self) -> int:
        return self._telemetry_count

    def on_telemetry(self, cb: Callable[[Telemetry], None]) -> None:
        self._telemetry_cb = cb

    def pause_heartbeat(self, paused: bool = True) -> None:
        """Testing aid: simulate a frozen client (the gateway should time out)."""
        self._heartbeat_enabled = not paused

    def close(self, bye: bool = True) -> None:
        if self._closed.is_set():
            return
        if bye:
            try:
                self._send(MsgType.BYE, b'')
            except OSError:
                pass
        self._closed.set()
        try:
            self._sock.close()
        finally:
            if self._udp:
                self._udp.close()

    @property
    def connected(self) -> bool:
        return not self._closed.is_set()

    # ---- internals ------------------------------------------------------------------------
    def _send(self, typ: MsgType, payload: bytes, flags: int = 0) -> int:
        with self._lock:
            self._seq += 1
            seq = self._seq
            data = encode_frame(Frame(typ, seq, time.monotonic_ns(), flags, payload))
            self._sock.sendall(data)
        return seq

    def _request(self, typ: MsgType, payload: bytes, flags: int = 0) -> Frame:
        waiter = {'event': threading.Event(), 'frame': None}
        with self._lock:
            self._seq += 1
            seq = self._seq
            self._pending[seq] = waiter
            self._sock.sendall(encode_frame(Frame(typ, seq, time.monotonic_ns(), flags, payload)))
        try:
            if not waiter['event'].wait(self.timeout):
                raise PhysicaError(f'{typ.name} timed out')
        finally:
            with self._lock:
                self._pending.pop(seq, None)
        return waiter['frame']

    def _expect_ack(self, f: Frame) -> None:
        if f.type == MsgType.NACK:
            raise CommandRejected(unpack_nack(f.payload))
        if f.type != MsgType.ACK:
            raise PhysicaError(f'expected ACK, got {f.type.name}')

    def _dispatch(self, f: Frame) -> None:
        with self._lock:
            if f.type == MsgType.STATUS and self._status_waiters:
                w = self._status_waiters.pop(0)
                w['frame'] = f
                w['event'].set()
                return
            key = None
            if f.type in (MsgType.ACK, MsgType.NACK):
                key = int.from_bytes(f.payload[:4], 'little')
            elif f.type == MsgType.ECHO:
                key = f.seq  # the server echoes our seq
            elif f.type == MsgType.HELLO_ACK:
                key = 1      # HELLO is always this client's first frame (seq 1)
            w = self._pending.get(key) if key is not None else None
            if w is not None:
                w['frame'] = f
                w['event'].set()
            elif f.type == MsgType.NACK:
                self.nacks.append(unpack_nack(f.payload))

    def _rx_loop(self):
        while not self._closed.is_set():
            try:
                data = self._sock.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break  # server closed the session (e.g. heartbeat timeout)
            for f in self._decoder.feed(data):
                self._dispatch(f)
        self._closed.set()

    def _udp_loop(self):
        while not self._closed.is_set():
            try:
                data = self._udp.recv(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            f = decode_datagram(data)
            if f is None or f.type != MsgType.TELEMETRY:
                continue
            t = unpack_telemetry(f.payload)
            t.received_monotonic_ns = time.monotonic_ns()
            with self._lock:
                self._telemetry = t
                self._telemetry_count += 1
            if self._telemetry_cb:
                self._telemetry_cb(t)

    def _heartbeat_loop(self):
        while not self._closed.wait(self.heartbeat_s):
            if self._heartbeat_enabled:
                try:
                    self._send(MsgType.HEARTBEAT, b'')
                except OSError:
                    break
