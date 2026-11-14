# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Camera/LiDAR geometry helpers."""

import math
from typing import Optional, Sequence


def pixel_to_bearing(u: float, fx: float, cx: float) -> float:
    """Horizontal bearing (rad) of image column u. Positive = left of the optical axis
    (REP 103: x forward, y left, z up in the robot frame)."""
    if fx <= 0:
        raise ValueError('fx must be > 0')
    return -math.atan2(u - cx, fx)


def range_at_bearing(ranges: Sequence[float], angle_min: float, angle_increment: float,
                     bearing: float, window_rad: float = 0.05, range_min: float = 0.0,
                     range_max: float = math.inf) -> Optional[float]:
    """Minimum valid LiDAR range within +-window of `bearing`; None if nothing valid.
    Handles angle wrap-around for 360 degree scanners."""
    if not ranges or angle_increment == 0:
        return None
    n = len(ranges)
    best = None
    steps = max(1, int(math.ceil(window_rad / abs(angle_increment))))
    centre = int(round((bearing - angle_min) / angle_increment))
    full_circle = abs(angle_increment * n) >= 2 * math.pi - 1e-3
    for k in range(centre - steps, centre + steps + 1):
        if full_circle:
            k %= n
        elif not 0 <= k < n:
            continue
        r = ranges[k]
        if r is None or not math.isfinite(r) or r < range_min or r > range_max:
            continue
        best = r if best is None else min(best, r)
    return best


def sector_minimums(ranges: Sequence[float], angle_min: float, angle_increment: float,
                    range_min: float = 0.0, range_max: float = math.inf,
                    front_half_angle: float = math.radians(30)):
    """Minimum range in front / left / right / rear sectors plus closest bearing.
    Front: |a| <= front_half_angle; left: front_half_angle < a < pi - front_half_angle; etc.
    Returns a dict; missing sectors are +inf."""
    res = {'front': math.inf, 'left': math.inf, 'right': math.inf, 'rear': math.inf,
           'closest_bearing': 0.0, 'valid': False}
    closest = math.inf
    for i, r in enumerate(ranges):
        if r is None or not math.isfinite(r) or r < range_min or r > range_max:
            continue
        res['valid'] = True
        a = math.atan2(math.sin(angle_min + i * angle_increment), math.cos(angle_min + i * angle_increment))
        if abs(a) <= front_half_angle:
            key = 'front'
        elif abs(a) >= math.pi - front_half_angle:
            key = 'rear'
        else:
            key = 'left' if a > 0 else 'right'
        res[key] = min(res[key], r)
        if r < closest:
            closest = r
            res['closest_bearing'] = a
    if len(ranges) > 0:
        res['valid'] = True  # a scan of only out-of-range returns means open space
    return res
