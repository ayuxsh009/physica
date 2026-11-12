# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
import math
import os

import numpy as np
import pytest

from physica_simulation.generate_map import extract_shapes, rasterize, write_map

WORLD = """<sdf version="1.9"><world name="t">
  <model name="ground"><static>true</static><link name="l"><collision name="c">
    <geometry><plane><normal>0 0 1</normal></plane></geometry></collision></link></model>
  <model name="b"><static>true</static><pose>1 2 0.5 0 0 0</pose><link name="l">
    <collision name="c"><geometry><box><size>1 0.5 1</size></box></geometry></collision></link></model>
  <model name="rot"><static>true</static><pose>-2 0 0.5 0 0 1.5707963</pose><link name="l">
    <collision name="c"><geometry><box><size>2 0.2 1</size></box></geometry></collision></link></model>
  <model name="cyl"><static>1</static><pose>0 -2 0 0 0 0</pose><link name="l">
    <collision name="c"><geometry><cylinder><radius>0.3</radius><length>1</length></cylinder></geometry></collision></link></model>
  <model name="dyn"><pose>5 5 0 0 0 0</pose><link name="l">
    <collision name="c"><geometry><box><size>1 1 1</size></box></geometry></collision></link></model>
</world></sdf>"""


def cell(grid, ox, oy, res, x, y):
    return grid[int((y - oy) / res), int((x - ox) / res)]


def test_extracts_only_static_box_and_cylinder():
    shapes = extract_shapes(WORLD)
    kinds = sorted(s[0] for s in shapes)
    assert kinds == ['box', 'box', 'cylinder']  # plane and dynamic model skipped


def test_rotated_box_pose():
    rot = [s for s in extract_shapes(WORLD) if s[0] == 'box' and s[1] == -2][0]
    assert rot[3] == pytest.approx(math.pi / 2, abs=1e-6)


def test_rasterize_occupancy():
    res = 0.05
    grid, ox, oy = rasterize(extract_shapes(WORLD), res)
    assert cell(grid, ox, oy, res, 1.0, 2.0) == 100      # box centre
    assert cell(grid, ox, oy, res, 1.45, 2.0) == 100     # inside x half-size 0.5
    assert cell(grid, ox, oy, res, 1.0, 2.4) == 0        # outside y half-size 0.25
    assert cell(grid, ox, oy, res, -2.0, 0.9) == 100     # rotated: long axis along y
    assert cell(grid, ox, oy, res, -1.5, 0.0) == 0
    assert cell(grid, ox, oy, res, 0.0, -2.0) == 100     # cylinder
    assert cell(grid, ox, oy, res, 0.0, 0.0) == 0
    # dynamic model at (5,5) is not in the map and not even in the bounds
    assert ox + grid.shape[1] * res < 5.0


def test_bounds_include_margin():
    grid, ox, oy = rasterize(extract_shapes(WORLD), 0.05, margin=0.5)
    assert ox == pytest.approx(-2.1 - 0.5, abs=1e-6)


def test_write_map_roundtrip(tmp_path):
    grid = np.zeros((4, 6), dtype=np.int8)
    grid[0, 0] = 100  # bottom-left cell
    prefix = os.path.join(tmp_path, 'm')
    write_map(grid, -1.0, -2.0, 0.1, prefix)
    data = open(prefix + '.pgm', 'rb').read()
    pixels = np.frombuffer(data[-24:], dtype=np.uint8).reshape(4, 6)
    assert pixels[3, 0] == 0 and pixels[0, 0] == 254  # flipped: bottom row is last
    yaml = open(prefix + '.yaml').read()
    assert 'origin: [-1.0000, -2.0000, 0.0]' in yaml
    assert 'resolution: 0.1' in yaml


def test_empty_world_rejected():
    with pytest.raises(ValueError):
        rasterize([])


def test_shipped_worlds_generate():
    here = os.path.join(os.path.dirname(__file__), '..', 'worlds')
    for name in ('arena', 'warehouse', 'obstacle_course', 'object_tracking'):
        with open(os.path.join(here, f'{name}.sdf')) as f:
            grid, _, _ = rasterize(extract_shapes(f.read()))
        assert 0.02 < (grid == 100).mean() < 0.5, name
