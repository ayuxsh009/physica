# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""8-connected A* on a cost grid (inf = blocked) with octile heuristic and line-of-sight
path simplification."""

import heapq
import math
from typing import List, Optional, Tuple

import numpy as np

Cell = Tuple[int, int]
_MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
          (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]


def octile(a: Cell, b: Cell) -> float:
    dy, dx = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dx + dy) + (math.sqrt(2) - 2) * min(dx, dy)


def nearest_free(cost: np.ndarray, cell: Cell, max_radius: int = 20) -> Optional[Cell]:
    """Closest traversable cell (ring search). Lets the robot plan out of an inflated zone."""
    h, w = cost.shape
    r0, c0 = cell
    if 0 <= r0 < h and 0 <= c0 < w and math.isfinite(cost[r0, c0]):
        return cell
    best, best_d = None, math.inf
    for rad in range(1, max_radius + 1):
        for dr in range(-rad, rad + 1):
            for dc in (-rad, rad) if abs(dr) != rad else range(-rad, rad + 1):
                r, c = r0 + dr, c0 + dc
                if 0 <= r < h and 0 <= c < w and math.isfinite(cost[r, c]):
                    d = math.hypot(dr, dc)
                    if d < best_d:
                        best, best_d = (r, c), d
        if best is not None:
            return best
    return None


def astar(cost: np.ndarray, start: Cell, goal: Cell, max_expansions: int = 500_000) -> Optional[List[Cell]]:
    h, w = cost.shape
    for r, c in (start, goal):
        if not (0 <= r < h and 0 <= c < w) or not math.isfinite(cost[r, c]):
            return None
    g = {start: 0.0}
    parent = {start: None}
    open_heap = [(octile(start, goal), 0.0, start)]
    closed = set()
    expansions = 0
    while open_heap:
        _, gc, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        if cur == goal:
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1]
        closed.add(cur)
        expansions += 1
        if expansions > max_expansions:
            return None
        r, c = cur
        for dr, dc, step in _MOVES:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < h and 0 <= nc < w):
                continue
            cc = cost[nr, nc]
            if not math.isfinite(cc):
                continue
            if dr and dc and (not math.isfinite(cost[r, nc]) or not math.isfinite(cost[nr, c])):
                continue  # no corner cutting
            ng = gc + step * cc
            if ng < g.get((nr, nc), math.inf):
                g[(nr, nc)] = ng
                parent[(nr, nc)] = cur
                heapq.heappush(open_heap, (ng + octile((nr, nc), goal), ng, (nr, nc)))
    return None


def line_cells(a: Cell, b: Cell) -> List[Cell]:
    """Bresenham line between two cells, inclusive."""
    (r0, c0), (r1, c1) = a, b
    cells = []
    dr, dc = abs(r1 - r0), abs(c1 - c0)
    sr, sc = (1 if r1 > r0 else -1), (1 if c1 > c0 else -1)
    err = dc - dr
    r, c = r0, c0
    while True:
        cells.append((r, c))
        if (r, c) == (r1, c1):
            return cells
        e2 = 2 * err
        if e2 > -dr:
            err -= dr
            c += sc
        if e2 < dc:
            err += dc
            r += sr


def line_of_sight(cost: np.ndarray, a: Cell, b: Cell, max_cost: float = 1.0) -> bool:
    """True if every cell on the line is free and no costlier than max_cost (so shortcuts
    don't hug walls the planner deliberately avoided)."""
    return all(math.isfinite(cost[r, c]) and cost[r, c] <= max_cost for r, c in line_cells(a, b))


def simplify(cost: np.ndarray, path: List[Cell], max_segment: int = 40) -> List[Cell]:
    if len(path) <= 2:
        return list(path)
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = min(len(path) - 1, i + max_segment)
        while j > i + 1 and not line_of_sight(cost, path[i], path[j], max(cost[path[i]], cost[path[j]], 1.0)):
            j -= 1
        out.append(path[j])
        i = j
    return out
