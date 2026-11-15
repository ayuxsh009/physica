# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Occupancy grid: static map from file + live LiDAR obstacle layer + inflation."""

import math
import os
from typing import Iterable, List, Optional, Tuple

import numpy as np
import yaml


def read_pgm(path: str) -> np.ndarray:
    with open(path, 'rb') as f:
        data = f.read()
    # Header: magic, optional comments, width height, maxval
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    if tokens[0] != b'P5':
        raise ValueError('only binary PGM (P5) supported')
    w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval > 255:
        raise ValueError('16-bit PGM not supported')
    pixels = np.frombuffer(data[i + 1:i + 1 + w * h], dtype=np.uint8)
    return pixels.reshape(h, w)


def disk_offsets(radius_cells: int) -> List[Tuple[int, int]]:
    r = radius_cells
    return [(dy, dx) for dy in range(-r, r + 1) for dx in range(-r, r + 1) if dx * dx + dy * dy <= r * r]


def _dilate_numpy(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    h, w = mask.shape
    out = np.zeros_like(mask)
    ys, xs = np.nonzero(mask)
    if ys.size == 0:
        return out
    for dy, dx in disk_offsets(radius_cells):
        yy, xx = ys + dy, xs + dx
        ok = (yy >= 0) & (yy < h) & (xx >= 0) & (xx < w)
        out[yy[ok], xx[ok]] = True
    return out


try:
    import cv2 as _cv2
except ImportError:  # pragma: no cover - OpenCV is a declared dependency
    _cv2 = None


def dilate(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """Binary dilation with a disk of `radius_cells`.

    Uses a single cv2.dilate call when OpenCV is available. The pure-numpy fallback issues
    ~100 small numpy calls; inside a multi-threaded rclpy process each call can wait up to the
    GIL switch interval (5 ms) to get the GIL back, which made one plan take ~9 s (measured)."""
    if radius_cells <= 0:
        return mask.copy()
    if _cv2 is None:
        return _dilate_numpy(mask, radius_cells)
    r = radius_cells
    kernel = np.zeros((2 * r + 1, 2 * r + 1), np.uint8)
    for dy, dx in disk_offsets(r):
        kernel[dy + r, dx + r] = 1
    return _cv2.dilate(mask.astype(np.uint8), kernel, borderType=_cv2.BORDER_CONSTANT, borderValue=0).astype(bool)


class OccupancyMap:
    """Row index = y, column = x, origin = world coordinates of cell (0, 0)'s corner."""

    def __init__(self, occupied: np.ndarray, resolution: float, origin: Tuple[float, float]):
        self.static = occupied.astype(bool)
        self.resolution = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]))
        self.dynamic = np.zeros_like(self.static)
        self._dyn_stamp = np.zeros(self.static.shape, dtype=np.float64)
        self._hits = np.zeros(self.static.shape, dtype=np.uint16)
        self._static_near = None  # lazily: static map dilated by `static_margin_cells`
        self.static_margin_cells = 3
        self.min_hits = 2  # a cell must be seen in >= min_hits scans to become an obstacle

    @classmethod
    def from_yaml(cls, yaml_path: str) -> 'OccupancyMap':
        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        img = read_pgm(os.path.join(os.path.dirname(yaml_path), meta['image']))
        occ_prob = (255 - img.astype(np.float64)) / 255.0
        if meta.get('negate', 0):
            occ_prob = 1.0 - occ_prob
        occupied = occ_prob > float(meta.get('occupied_thresh', 0.65))
        return cls(occupied[::-1, :], meta['resolution'], meta['origin'][:2])  # flip: row 0 = min y

    @property
    def shape(self):
        return self.static.shape

    def world_to_cell(self, x: float, y: float) -> Tuple[int, int]:
        return (int(math.floor((y - self.origin[1]) / self.resolution)),
                int(math.floor((x - self.origin[0]) / self.resolution)))

    def cell_to_world(self, row: int, col: int) -> Tuple[float, float]:
        return (self.origin[0] + (col + 0.5) * self.resolution,
                self.origin[1] + (row + 0.5) * self.resolution)

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.shape[0] and 0 <= col < self.shape[1]

    def add_obstacle_points(self, points: Iterable[Tuple[float, float]], stamp: float):
        """Accumulate LiDAR hits (one call per scan). Hits within `static_margin_cells` of known
        static geometry are ignored (known walls seen with noise / pose error). A cell becomes a
        dynamic obstacle once hit in `min_hits` calls, which filters single-scan noise."""
        if self._static_near is None:
            self._static_near = dilate(self.static, self.static_margin_cells)
        seen = set()
        for x, y in points:
            r, c = self.world_to_cell(x, y)
            if (r, c) in seen or not self.in_bounds(r, c) or self._static_near[r, c]:
                continue
            seen.add((r, c))
            self._hits[r, c] = min(self._hits[r, c] + 1, 1000)
            self._dyn_stamp[r, c] = stamp
            if self._hits[r, c] >= self.min_hits:
                self.dynamic[r, c] = True

    def expire_dynamic(self, now: float, max_age: float):
        old = (self._hits > 0) & ((now - self._dyn_stamp) > max_age)
        self.dynamic[old] = False
        self._hits[old] = 0

    def clear_dynamic(self):
        self.dynamic[:] = False
        self._hits[:] = 0

    def occupied(self, include_dynamic: bool = True) -> np.ndarray:
        return (self.static | self.dynamic) if include_dynamic else self.static.copy()

    def inflated(self, radius_m: float, include_dynamic: bool = True) -> np.ndarray:
        return dilate(self.occupied(include_dynamic), int(math.ceil(radius_m / self.resolution)))

    def cost_grid(self, inflation_m: float, soft_m: float, soft_cost: float = 4.0,
                  include_dynamic: bool = True) -> np.ndarray:
        """inf where the robot cannot be, 1 in open space, 1 + soft_cost near obstacles.
        The static layer's inflation is cached (the static map never changes)."""
        rh = int(math.ceil(inflation_m / self.resolution))
        rs = int(math.ceil(soft_m / self.resolution))
        cache = self.__dict__.setdefault('_static_cache', {})
        if (rh, rs) not in cache:
            cache[(rh, rs)] = (dilate(self.static, rh), dilate(self.static, rs))
        hard, soft = (a.copy() for a in cache[(rh, rs)])
        if include_dynamic and self.dynamic.any():
            hard |= dilate(self.dynamic, rh)
            soft |= dilate(self.dynamic, rs)
        cost = np.ones(self.shape, dtype=np.float64)
        cost[soft] += soft_cost
        cost[hard] = np.inf
        return cost

    def downsample(self, factor: int) -> 'OccupancyMap':
        """Max-pool by `factor` (conservative: any occupied fine cell -> occupied)."""
        if factor <= 1:
            return self
        h, w = self.shape
        H, W = h // factor, w // factor

        def pool(a):
            return a[:H * factor, :W * factor].reshape(H, factor, W, factor).any(axis=(1, 3))
        m = OccupancyMap(pool(self.static), self.resolution * factor, self.origin)
        m.dynamic = pool(self.dynamic)
        return m


def scan_to_world_points(ranges, angle_min, angle_increment, range_min, range_max,
                         pose: Tuple[float, float, float], lidar_offset_x: float = 0.0,
                         max_range: Optional[float] = None) -> List[Tuple[float, float]]:
    x0, y0, th = pose
    lx = x0 + lidar_offset_x * math.cos(th)
    ly = y0 + lidar_offset_x * math.sin(th)
    pts = []
    limit = min(range_max, max_range) if max_range else range_max
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > limit:
            continue
        a = th + angle_min + i * angle_increment
        pts.append((lx + r * math.cos(a), ly + r * math.sin(a)))
    return pts
