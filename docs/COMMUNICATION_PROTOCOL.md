# Physica Network Protocol v1

Binary, length-prefixed, CRC-protected frames between non-ROS clients and the
`network_gateway` node (`ros2_ws/src/physica_network`). Reference implementations:
C++ `physica_network/protocol.hpp` + `frame_codec.cpp`, Python `sdk/python/physica_sdk/protocol.py`.
Both are tested against the same golden frame (`test_codec.cpp::GoldenFrameMatchesPythonSdk`,
`tests/test_protocol.py::test_golden_frame_matches_cpp_gateway`).

## Transport

| Channel | Default | Direction | Content |
|---|---|---|---|
| TCP | `127.0.0.1:7400` | both | commands, replies, heartbeats, ECHO |
| UDP | client-chosen port (sent in HELLO) | gateway → client | `TELEMETRY` at 10 Hz |

Localhost only by default. Binding another address requires `allow_remote:=true` and logs a
security warning. **There is no authentication or encryption**: anyone who can reach the port
can drive the robot. Use an SSH tunnel or VPN if remote access is needed.

## Frame

All integers and floats are little-endian; floats are IEEE-754.

| Offset | Size | Field | Notes |
|---|---|---|---|
| 0 | 4 | magic | ASCII `PHY1` |
| 4 | 1 | version | `1` |
| 5 | 1 | type | see table below |
| 6 | 2 | flags | bit 0: ACK requested (MOVE only); others reserved = 0 |
| 8 | 4 | seq | sender's sequence number |
| 12 | 8 | timestamp_ns | sender's `CLOCK_MONOTONIC`; meaningful only on the same host |
| 20 | 4 | payload_len | ≤ 4096 |
| 24 | n | payload | |
| 24+n | 4 | crc32 | CRC-32/ISO-HDLC (zlib) over bytes `[0, 24+n)` |

Receivers resynchronise on a stream by scanning for the next `PHY1`. Frames with a wrong
CRC, version, unknown type or oversize length are dropped; the gateway answers with
`NACK(BAD_FRAME)`.

## Message types

| # | Type | Dir | Payload | Reply |
|---|---|---|---|---|
| 1 | HELLO | C→S | `u16 client_version, u16 udp_port (0 = no telemetry), char[32] name` | HELLO_ACK |
| 2 | HELLO_ACK | S→C | `u32 session_id, u16 heartbeat_ms, u16 timeout_ms` | – |
| 3 | HEARTBEAT | C→S | empty | – |
| 4 | MOVE | C→S | `f64 linear (m/s), f64 angular (rad/s), f32 ttl_s, u8 priority` (21 B) | ACK if flag bit 0, NACK on error |
| 5 | STATUS_REQ | C→S | empty | STATUS |
| 6 | STATUS | S→C | `u8 mode, u8 safety_level, u8 estop, f64 x, y, theta, linear, angular` (43 B) | – |
| 7 | ESTOP | C→S | UTF-8 reason (optional) | ACK / NACK(UNAVAILABLE) |
| 8 | ACK | S→C | `u32 acked_seq, u8 acked_type` | – |
| 9 | NACK | S→C | `u32 seq, u8 type, u8 code, UTF-8 message` | – |
| 10 | TELEMETRY | S→C (UDP) | `u32 session, u64 sequence, f64 x, y, theta, linear, angular, u8 mode, u8 safety_level, u8 estop, f32 min_obstacle` (59 B) | – |
| 11 | ECHO | both | arbitrary; echoed with the same seq | ECHO |
| 12 | BYE | C→S | empty | connection closed |
| 13 | SET_MODE | C→S | `u8 mode` (0 IDLE, 1 MANUAL, 2 AUTONOMOUS, 3 EXTERNAL) | ACK / NACK(REJECTED) |

`SET_MODE` is an addition to the message list in PLAN.md §6 (an external client must be able
to select EXTERNAL mode).

NACK codes: 1 BAD_FRAME, 2 NO_SESSION, 3 INVALID_VALUE, 4 REJECTED, 5 RATE_LIMITED,
6 UNKNOWN_TYPE, 7 UNAVAILABLE.

## Session rules

1. Connect, send `HELLO`, receive `HELLO_ACK`. Everything except `ESTOP` and `ECHO` requires a
   session (`NACK(NO_SESSION)` otherwise). **ESTOP never requires a handshake.**
2. Send any frame at least every `heartbeat_ms` (500 ms). With no frame for `timeout_ms`
   (2000 ms) the gateway publishes a zero command (if this session's command is the one in
   effect) and closes the connection. The same happens on TCP disconnect and on `BYE`.
3. `MOVE` is published as `RobotCommand(source=EXTERNAL)` on `/physica/cmd/external`. It only
   moves the robot when the control mode is EXTERNAL, and always passes through
   `motion_controller` (acceleration limits) and `safety_controller` (limits, obstacles, e-stop).
4. A MOVE is valid for `ttl_s` (≤ 2 s, measured on arrival). Stream MOVEs faster than 1/ttl
   for continuous motion; if they stop, the robot stops after the TTL.
5. Gateway-side sanity bounds: |linear| ≤ 2 m/s, |angular| ≤ 4 rad/s, 0 < ttl ≤ 2 s; at most
   100 MOVE/s per session (token bucket). Real limits are enforced by `safety_controller`.
6. Within the EXTERNAL source, a command with lower `priority` than an unexpired held command
   is ignored (tie-breaking between several external clients).

## Example (Python SDK)

```python
from physica_sdk import Mode, PhysicaClient

with PhysicaClient('127.0.0.1', 7400, name='demo') as c:
    print('RTT', c.echo() * 1e3, 'ms')
    c.set_mode(Mode.EXTERNAL)
    for _ in range(40):
        c.move(0.2, 0.0, ttl_s=0.3)   # 20 Hz stream
        time.sleep(0.05)
    print(c.latest_telemetry())
    c.stop()
```

## Measured (localhost, see docs/BENCHMARKS.md)

TCP ECHO round trip p50 ≈ 0.09 ms; MOVE → first wheel command p50 ≈ 7 ms (dominated by the 50 Hz
control loop); network ESTOP → wheel command zero ≈ 1 ms; heartbeat timeout → session closed in
2.0 s.
