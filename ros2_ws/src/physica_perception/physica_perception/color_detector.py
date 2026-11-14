# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Classical colour-blob detection in HSV space (OpenCV). Rule-based: confidence is 1.0 and
means "matched the rule", not a probability."""

from dataclasses import dataclass, field
from typing import Dict, List, Sequence, Tuple

import cv2
import numpy as np

# OpenCV HSV: H in [0, 180). Red wraps around 0, hence two ranges.
DEFAULT_RANGES: Dict[str, Sequence[Tuple[Tuple[int, int, int], Tuple[int, int, int]]]] = {
    'red': [((0, 120, 70), (8, 255, 255)), ((170, 120, 70), (180, 255, 255))],
    'green': [((40, 100, 60), (85, 255, 255))],
    'blue': [((100, 120, 60), (130, 255, 255))],
    'yellow': [((20, 120, 100), (35, 255, 255))],
}


@dataclass
class Blob:
    class_name: str
    x: int
    y: int
    w: int
    h: int
    area: float
    cx: float = field(init=False)
    cy: float = field(init=False)

    def __post_init__(self):
        self.cx = self.x + self.w / 2.0
        self.cy = self.y + self.h / 2.0


def color_mask(hsv: np.ndarray, ranges) -> np.ndarray:
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lo, hi in ranges:
        mask |= cv2.inRange(hsv, np.array(lo, dtype=np.uint8), np.array(hi, dtype=np.uint8))
    return mask


def detect_blobs(bgr: np.ndarray, ranges=None, min_area: float = 40.0,
                 max_per_class: int = 5) -> List[Blob]:
    """Return blobs (largest first per class) whose contour area >= min_area pixels."""
    if bgr is None or bgr.ndim != 3 or bgr.shape[2] != 3:
        raise ValueError('expected an HxWx3 BGR image')
    ranges = ranges or DEFAULT_RANGES
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    kernel = np.ones((3, 3), np.uint8)
    out: List[Blob] = []
    for name, rng in ranges.items():
        mask = cv2.morphologyEx(color_mask(hsv, rng), cv2.MORPH_OPEN, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        blobs = []
        for c in contours:
            area = cv2.contourArea(c)
            if area >= min_area:
                x, y, w, h = cv2.boundingRect(c)
                blobs.append(Blob(name, x, y, w, h, float(area)))
        blobs.sort(key=lambda b: b.area, reverse=True)
        out.extend(blobs[:max_per_class])
    return out
