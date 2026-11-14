# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Greedy nearest-centroid multi-object tracker with per-class association."""

import math
from dataclasses import dataclass
from typing import Dict, List, Sequence, Tuple


@dataclass
class Track:
    track_id: int
    class_name: str
    cx: float
    cy: float
    missed: int = 0
    hits: int = 1


class CentroidTracker:

    def __init__(self, max_distance_px: float = 60.0, max_missed: int = 5):
        self.max_distance = max_distance_px
        self.max_missed = max_missed
        self.tracks: Dict[int, Track] = {}
        self._next_id = 1

    def update(self, detections: Sequence[Tuple[str, float, float]]) -> List[int]:
        """detections: (class_name, cx, cy). Returns a track id per detection (same order)."""
        ids = [-1] * len(detections)
        pairs = []
        for di, (cls, cx, cy) in enumerate(detections):
            for t in self.tracks.values():
                if t.class_name == cls:
                    d = math.hypot(cx - t.cx, cy - t.cy)
                    if d <= self.max_distance:
                        pairs.append((d, di, t.track_id))
        pairs.sort()
        used_d, used_t = set(), set()
        for _, di, tid in pairs:
            if di in used_d or tid in used_t:
                continue
            used_d.add(di)
            used_t.add(tid)
            t = self.tracks[tid]
            t.cx, t.cy = detections[di][1], detections[di][2]
            t.missed = 0
            t.hits += 1
            ids[di] = tid
        for tid, t in list(self.tracks.items()):
            if tid not in used_t:
                t.missed += 1
                if t.missed > self.max_missed:
                    del self.tracks[tid]
        for di, (cls, cx, cy) in enumerate(detections):
            if ids[di] == -1:
                tid = self._next_id
                self._next_id += 1
                self.tracks[tid] = Track(tid, cls, cx, cy)
                ids[di] = tid
        return ids
