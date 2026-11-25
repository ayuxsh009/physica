# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Common state container shared by the ROS bridge and the fake bridge."""

import asyncio
import collections
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

MODE_NAMES = ['IDLE', 'MANUAL', 'AUTONOMOUS', 'EXTERNAL']
SAFETY_NAMES = ['OK', 'LIMITED', 'BLOCKED', 'ESTOP', 'FAULT']


class BridgeBase:
    """Holds the latest robot state behind a lock and fans events out to asyncio subscribers
    via loop.call_soon_threadsafe (the ROS thread never touches the event loop directly)."""

    kind = 'base'

    def __init__(self, history_s: float = 120.0):
        self.lock = threading.Lock()
        self.state: Dict[str, Any] = {
            'connected': False, 'telemetry': None, 'safety': None, 'autonomy_state': 'UNKNOWN',
            'objects': [], 'obstacles': None, 'path': [], 'scan_points': [], 'ground_truth': None,
            'navigation': {'active': False, 'goal': None, 'feedback': None, 'result': None},
            'metrics': {}, 'last_update': 0.0,
        }
        self.map: Optional[Dict[str, Any]] = None
        self.map_version = 0
        self.logs = collections.deque(maxlen=1000)
        self.metric_history = collections.defaultdict(lambda: collections.deque(maxlen=int(history_s)))
        self.camera_jpeg: Optional[bytes] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._subscribers: List[asyncio.Queue] = []

    # ---- asyncio side ---------------------------------------------------------------------
    def attach_loop(self, loop: asyncio.AbstractEventLoop):
        self._loop = loop

    def subscribe(self) -> asyncio.Queue:
        q: asyncio.Queue = asyncio.Queue(maxsize=100)
        self._subscribers.append(q)
        return q

    def unsubscribe(self, q: asyncio.Queue):
        if q in self._subscribers:
            self._subscribers.remove(q)

    def _deliver(self, event):
        for q in list(self._subscribers):
            if q.full():  # slow websocket: drop its oldest event rather than block
                try:
                    q.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            q.put_nowait(event)

    # ---- called from any thread -----------------------------------------------------------
    def emit(self, kind: str, data: Any):
        loop = self._loop
        if loop is not None and not loop.is_closed():
            loop.call_soon_threadsafe(self._deliver, {'type': kind, 'data': data})

    def add_log(self, level: str, name: str, msg: str, stamp: Optional[float] = None):
        entry = {'t': stamp or time.time(), 'level': level, 'node': name, 'msg': msg}
        with self.lock:
            self.logs.append(entry)
        self.emit('log', entry)

    def add_metric(self, name: str, sample: Dict[str, float]):
        with self.lock:
            self.metric_history[name].append(dict(sample, t=time.time()))
            self.state['metrics'][name] = sample

    def snapshot(self) -> Dict[str, Any]:
        with self.lock:
            s = dict(self.state)
            s['map_version'] = self.map_version
            s['bridge'] = self.kind
            return s

    def get_logs(self, limit: int = 200, level: Optional[str] = None) -> List[dict]:
        with self.lock:
            logs = list(self.logs)
        if level:
            logs = [entry for entry in logs if entry['level'] == level.upper()]
        return logs[-limit:]

    def get_metric_history(self) -> Dict[str, list]:
        with self.lock:
            return {k: list(v) for k, v in self.metric_history.items()}

    # ---- commands: implemented by subclasses; return (ok, message) -------------------------
    def set_mode(self, mode: int) -> Tuple[bool, str]:
        raise NotImplementedError

    def velocity(self, linear: float, angular: float) -> Tuple[bool, str]:
        raise NotImplementedError

    def estop(self, reason: str) -> Tuple[bool, str]:
        raise NotImplementedError

    def reset(self, confirmation: str) -> Tuple[bool, str]:
        raise NotImplementedError

    def navigate(self, x: float, y: float, tolerance: float) -> Tuple[bool, str]:
        raise NotImplementedError

    def mission(self, waypoints: List[Tuple[float, float]], loop: bool) -> Tuple[bool, str]:
        raise NotImplementedError

    def cancel(self) -> Tuple[bool, str]:
        raise NotImplementedError

    def follow(self, target: str) -> Tuple[bool, str]:
        raise NotImplementedError

    def start(self):
        pass

    def stop(self):
        pass
