# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""FakeBridge: a ROS-free stand-in with a toy unicycle model, used by the backend tests and
for dashboard development without the robot stack. Clearly reported as bridge='fake' by
/api/health and in every state snapshot; it is not a simulator of the real robot."""

import base64
import math
import threading
import time

import numpy as np

from physica_backend.bridge_base import BridgeBase


class FakeBridge(BridgeBase):
    kind = 'fake'

    def __init__(self, rate_hz: float = 20.0):
        super().__init__()
        self.rate = rate_hz
        self.pose = [0.0, 0.0, 0.0]
        self.cmd = (0.0, 0.0, 0.0)  # v, w, expiry
        self.mode = 0
        self.estop_latched = False
        self.goal = None
        self.seq = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        grid = np.zeros((100, 100), np.uint8)
        grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 1
        grid[40:60, 70:72] = 1
        self.map = {'width': 100, 'height': 100, 'resolution': 0.1, 'origin': [-5.0, -5.0],
                    'encoding': 'base64 uint8 row-major, row 0 = min y; 0 free, 1 occupied, 255 unknown',
                    'data': base64.b64encode(grid.tobytes()).decode()}
        self.map_version = 1

    def start(self):
        self._thread.start()
        self.add_log('INFO', 'fake_bridge', 'FakeBridge started (no ROS): toy kinematics only')

    def stop(self):
        self._stop.set()

    def _run(self):
        dt = 1.0 / self.rate
        while not self._stop.wait(dt):
            v, w, exp = self.cmd
            if self.estop_latched or time.time() > exp:
                v = w = 0.0
            if self.goal and self.mode == 2 and not self.estop_latched:
                gx, gy = self.goal
                d = math.hypot(gx - self.pose[0], gy - self.pose[1])
                if d < 0.2:
                    self.goal = None
                    with self.lock:
                        self.state['navigation'].update(active=False, result={'success': True, 'reason': 'goal reached'})
                    self.state['autonomy_state'] = 'GOAL_REACHED'
                else:
                    err = math.atan2(gy - self.pose[1], gx - self.pose[0]) - self.pose[2]
                    err = math.atan2(math.sin(err), math.cos(err))
                    v, w = (0.3 if abs(err) < 0.5 else 0.0), max(-1.0, min(1.0, 2 * err))
            self.pose[2] += w * dt
            self.pose[0] += v * math.cos(self.pose[2]) * dt
            self.pose[1] += v * math.sin(self.pose[2]) * dt
            self.seq += 1
            with self.lock:
                self.state['telemetry'] = {'robot_id': 'fake', 'sequence': self.seq, 'x': self.pose[0],
                                           'y': self.pose[1], 'theta': self.pose[2], 'linear': v, 'angular': w,
                                           'mode': self.mode, 'autonomy_state': self.state['autonomy_state']}
                self.state['safety'] = {'level': 3 if self.estop_latched else 0,
                                        'violations': ['estop_latched'] if self.estop_latched else [],
                                        'min_obstacle': 2.0, 'estop': self.estop_latched}
                self.state['connected'] = True
                self.state['last_update'] = time.time()
            if self.seq % int(self.rate) == 0:
                self.add_metric('motion_controller', {'cpu_percent': 1.0, 'memory_mb': 20.0, 'loop_hz': 50.0,
                                                      'loop_jitter_ms': 0.01, 'loop_exec_ms': 0.02,
                                                      'command_latency_ms_mean': 0.3, 'command_latency_ms_p99': 0.5,
                                                      'throughput_hz': 10.0, 'dropped': 0})

    def set_mode(self, mode):
        if self.estop_latched and mode != 0:
            return False, 'emergency stop latched; reset first'
        self.mode = mode
        return True, f'mode {mode}'

    def velocity(self, linear, angular):
        if self.mode != 1:
            return True, 'sent (ignored: mode is not MANUAL)'
        self.cmd = (linear, angular, time.time() + 0.3)
        return True, 'sent'

    def estop(self, reason):
        self.estop_latched = True
        self.mode = 0
        self.goal = None
        self.add_log('WARN', 'fake_bridge', f'EMERGENCY STOP: {reason}')
        return True, 'emergency stop latched'

    def reset(self, confirmation):
        if confirmation != 'RESET':
            return False, 'confirmation must be exactly "RESET"'
        self.estop_latched = False
        return True, 'emergency stop cleared'

    def navigate(self, x, y, tolerance):
        if self.estop_latched:
            return False, 'goal rejected (e-stop latched?)'
        self.mode = 2
        self.goal = (x, y)
        with self.lock:
            self.state['navigation'] = {'active': True, 'goal': f'navigate to ({x:.2f}, {y:.2f})',
                                        'feedback': None, 'result': None}
            self.state['autonomy_state'] = 'NAVIGATING'
        return True, 'goal accepted'

    def mission(self, waypoints, loop):
        return self.navigate(*waypoints[0], 0.25)

    def cancel(self):
        self.goal = None
        with self.lock:
            self.state['navigation']['active'] = False
            self.state['autonomy_state'] = 'IDLE'
        return True, 'cancel requested'

    def follow(self, target):
        return True, f'follow "{target}" requested (fake: no perception)'
