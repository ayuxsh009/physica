#!/usr/bin/env python3
# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Keyboard teleoperation over the network gateway. w/s/a/d to drive, space to stop,
e for emergency stop, q to quit. Requires a terminal (uses termios)."""

import select
import sys
import termios
import tty

import os  # noqa: E402
import sys  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))  # run from a checkout
from physica_sdk import Mode, PhysicaClient

KEYS = {'w': (0.3, 0.0), 's': (-0.2, 0.0), 'a': (0.0, 0.8), 'd': (0.0, -0.8), ' ': (0.0, 0.0)}


def main():
    old = termios.tcgetattr(sys.stdin)
    with PhysicaClient(name='teleop') as c:
        c.set_mode(Mode.EXTERNAL)
        print(__doc__)
        tty.setcbreak(sys.stdin.fileno())
        try:
            v = w = 0.0
            while True:
                if select.select([sys.stdin], [], [], 0.05)[0]:
                    k = sys.stdin.read(1)
                    if k == 'q':
                        break
                    if k == 'e':
                        c.estop('keyboard')
                        print('E-STOP sent')
                    v, w = KEYS.get(k, (v, w))
                c.move(v, w, ttl_s=0.3)
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
            c.stop()


if __name__ == '__main__':
    main()
