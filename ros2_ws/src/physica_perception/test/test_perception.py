# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
import math

import numpy as np
import pytest

from physica_perception.color_detector import detect_blobs
from physica_perception.geometry import pixel_to_bearing, range_at_bearing, sector_minimums
from physica_perception.onnx_detector import OnnxDetector, decode_outputs, nms, postprocess
from physica_perception.tracker import CentroidTracker


def scene():
    img = np.full((240, 320, 3), 128, dtype=np.uint8)  # grey background
    img[100:140, 50:80] = (0, 0, 230)    # red in BGR
    img[20:40, 200:260] = (20, 200, 20)  # green
    img[200:203, 300:303] = (230, 0, 0)  # tiny blue: below min_area
    return img


def test_detects_colour_blobs():
    blobs = {b.class_name: b for b in detect_blobs(scene(), min_area=40)}
    assert set(blobs) == {'red', 'green'}
    r = blobs['red']
    assert (r.x, r.y, r.w, r.h) == (50, 100, 30, 40)
    assert r.cx == pytest.approx(65.0)


def test_grey_image_has_no_detections():
    assert detect_blobs(np.full((50, 50, 3), 128, np.uint8)) == []


def test_bad_image_rejected():
    with pytest.raises(ValueError):
        detect_blobs(np.zeros((10, 10), np.uint8))


def test_bearing_sign_convention():
    assert pixel_to_bearing(160, 277.0, 160) == pytest.approx(0.0)
    assert pixel_to_bearing(0, 277.0, 160) > 0     # left of centre -> positive
    assert pixel_to_bearing(320, 277.0, 160) < 0
    assert pixel_to_bearing(160 + 277, 277.0, 160) == pytest.approx(-math.pi / 4)


def test_range_at_bearing_with_wraparound():
    n = 360
    inc = 2 * math.pi / n
    ranges = [5.0] * n
    ranges[0] = 1.0       # angle -pi
    ranges[180] = 2.0     # angle 0
    assert range_at_bearing(ranges, -math.pi, inc, 0.0, 0.02) == pytest.approx(2.0)
    assert range_at_bearing(ranges, -math.pi, inc, math.pi, 0.02) == pytest.approx(1.0)  # wraps
    assert range_at_bearing([math.inf] * 10, 0, 0.1, 0.3) is None


def test_sector_minimums():
    n = 360
    inc = 2 * math.pi / n
    ranges = [10.0] * n
    ranges[180] = 1.0   # front (0 rad)
    ranges[270] = 2.0   # +pi/2 left
    ranges[90] = 3.0    # -pi/2 right
    ranges[0] = 4.0     # rear
    s = sector_minimums(ranges, -math.pi, inc)
    assert (s['front'], s['left'], s['right'], s['rear']) == (1.0, 2.0, 3.0, 4.0)
    assert s['closest_bearing'] == pytest.approx(0.0, abs=1e-9)


def test_tracker_keeps_ids_and_expires():
    t = CentroidTracker(max_distance_px=30, max_missed=2)
    a = t.update([('red', 10, 10), ('green', 100, 100)])
    b = t.update([('green', 105, 98), ('red', 14, 12)])
    assert b == [a[1], a[0]]
    c = t.update([('red', 200, 200)])  # too far: new track
    assert c[0] not in a
    for _ in range(3):
        t.update([])
    assert t.tracks == {}


def test_tracker_does_not_mix_classes():
    t = CentroidTracker()
    a = t.update([('red', 10, 10)])
    b = t.update([('blue', 10, 10)])
    assert a != b


def test_yolox_decode_and_postprocess():
    size = (64, 64)
    n = sum((64 // s) ** 2 for s in (8, 16, 32))  # 64 + 16 + 4
    raw = np.zeros((n, 5 + 3), np.float32)
    raw[:, 4] = 0.0
    # anchor 9 at stride 8: grid (1,1) -> centre (1+0.5)*8 = 12
    raw[9, :4] = (0.5, 0.5, math.log(2.0), math.log(1.0))
    raw[9, 4] = 0.9
    raw[9, 5 + 2] = 0.8
    dec = decode_outputs(raw, size)
    assert dec[9, :4] == pytest.approx((12.0, 12.0, 16.0, 8.0))
    dets = postprocess(dec, ratio=0.5, score_thr=0.5, classes=('a', 'b', 'c'))
    assert len(dets) == 1 and dets[0].class_name == 'c'
    assert dets[0].score == pytest.approx(0.72)
    assert (dets[0].x1, dets[0].y1, dets[0].x2, dets[0].y2) == pytest.approx((8, 16, 40, 32))


def test_decode_rejects_wrong_anchor_count():
    with pytest.raises(ValueError):
        decode_outputs(np.zeros((5, 8)), (64, 64))


def test_nms_suppresses_overlap():
    boxes = np.array([[0, 0, 10, 10], [1, 1, 11, 11], [50, 50, 60, 60]], float)
    keep = nms(boxes, np.array([0.9, 0.8, 0.7]), 0.5)
    assert keep == [0, 2]


def test_missing_model_degrades_gracefully():
    d = OnnxDetector('/nonexistent/model.onnx')
    assert not d.available
    assert d.detect(np.zeros((10, 10, 3), np.uint8)) == []
