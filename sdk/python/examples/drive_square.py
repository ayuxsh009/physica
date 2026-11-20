#!/usr/bin/env python3
# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Drive a ~1 m square through the network gateway and print telemetry.

    python3 examples/drive_square.py [--host 127.0.0.1] [--port 7400]
"""

import argparse
import math
import time

import os  # noqa: E402
import sys  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))  # run from a checkout
from physica_sdk import Mode, PhysicaClient


def stream(c, v, w, seconds, rate=20):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        c.move(v, w, ttl_s=0.3)
        time.sleep(1 / rate)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=7400)
    a = ap.parse_args()
    with PhysicaClient(a.host, a.port, name='drive_square') as c:
        print(f'session {c.session_id}, RTT {c.echo() * 1e3:.2f} ms')
        c.set_mode(Mode.EXTERNAL)
        for side in range(4):
            stream(c, 0.25, 0.0, 4.0)
            stream(c, 0.0, 0.6, math.pi / 2 / 0.6)
            t = c.latest_telemetry()
            if t:
                print(f'side {side + 1}: x={t.x:.2f} y={t.y:.2f} theta={t.theta:.2f} safety={t.safety_level}')
        c.stop()
        print(f'telemetry packets received: {c.telemetry_count}')


if __name__ == '__main__':
    main()
