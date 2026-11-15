# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
import math
import os

import numpy as np
import pytest

from physica_autonomy.astar import astar, line_cells, nearest_free, simplify
from physica_autonomy.occupancy import OccupancyMap, dilate, read_pgm, scan_to_world_points


def wall_map():
    occ = np.zeros((20, 20), bool)
    occ[0:15, 10] = True  # wall with a gap at the top (rows 15..19)
    return OccupancyMap(occ, 0.1, (0.0, 0.0))


def test_astar_goes_around_wall():
    m = wall_map()
    cost = m.cost_grid(0.0, 0.0)
    path = astar(cost, (2, 2), (2, 17))
    assert path is not None
    assert path[0] == (2, 2) and path[-1] == (2, 17)
    assert max(r for r, _ in path) >= 15  # had to use the gap
    for (r0, c0), (r1, c1) in zip(path, path[1:]):
        assert max(abs(r1 - r0), abs(c1 - c0)) == 1
        assert not m.static[r1, c1]


def test_astar_optimal_on_open_grid():
    cost = np.ones((10, 10))
    path = astar(cost, (0, 0), (9, 9))
    assert len(path) == 10  # pure diagonal


def test_astar_no_path():
    cost = np.ones((5, 5))
    cost[:, 2] = np.inf
    assert astar(cost, (0, 0), (0, 4)) is None
    assert astar(cost, (0, 2), (0, 4)) is None  # start blocked


def test_no_corner_cutting():
    cost = np.ones((3, 3))
    cost[0, 1] = np.inf
    cost[1, 0] = np.inf
    assert astar(cost, (0, 0), (1, 1)) is None


def test_inflation():
    occ = np.zeros((11, 11), bool)
    occ[5, 5] = True
    inf = dilate(occ, 2)
    assert inf[5, 7] and inf[3, 5] and not inf[5, 8] and not inf[7, 7]


def test_nearest_free():
    cost = np.ones((7, 7))
    cost[2:5, 2:5] = np.inf
    assert nearest_free(cost, (3, 3)) in {(1, 3), (5, 3), (3, 1), (3, 5)}
    assert nearest_free(cost, (0, 0)) == (0, 0)


def test_simplify_reduces_waypoints_and_stays_free():
    m = wall_map()
    cost = m.cost_grid(0.0, 0.0)
    path = astar(cost, (2, 2), (2, 17))
    simple = simplify(cost, path)
    assert len(simple) < len(path)
    assert simple[0] == path[0] and simple[-1] == path[-1]
    for a, b in zip(simple, simple[1:]):
        assert all(math.isfinite(cost[c]) for c in line_cells(a, b))


def test_world_cell_roundtrip():
    m = OccupancyMap(np.zeros((10, 20), bool), 0.05, (-1.0, -0.5))
    r, c = m.world_to_cell(0.0, 0.0)
    assert (r, c) == (10, 20) or m.in_bounds(r, c) is False
    x, y = m.cell_to_world(3, 4)
    assert m.world_to_cell(x, y) == (3, 4)


def test_dynamic_layer_add_and_expire():
    m = OccupancyMap(np.zeros((10, 10), bool), 0.1, (0.0, 0.0))
    m.add_obstacle_points([(0.55, 0.55)], stamp=10.0)
    assert not m.dynamic[5, 5]          # one scan is not enough (noise filter)
    m.add_obstacle_points([(0.55, 0.55), (0.56, 0.56)], stamp=10.0)  # same cell twice in one scan counts once
    assert m.dynamic[5, 5]
    m.expire_dynamic(now=15.0, max_age=10.0)
    assert m.dynamic[5, 5]
    m.expire_dynamic(now=25.0, max_age=10.0)
    assert not m.dynamic[5, 5]


def test_downsample_is_conservative():
    occ = np.zeros((4, 4), bool)
    occ[0, 1] = True
    d = OccupancyMap(occ, 0.05, (0, 0)).downsample(2)
    assert d.shape == (2, 2) and d.static[0, 0] and not d.static[1, 1]
    assert d.resolution == pytest.approx(0.1)


def test_scan_to_world_points():
    pts = scan_to_world_points([1.0, math.inf], 0.0, math.pi / 2, 0.1, 10.0,
                               pose=(1.0, 2.0, math.pi / 2), lidar_offset_x=0.1)
    assert len(pts) == 1
    assert pts[0] == pytest.approx((1.0, 3.1))


def test_load_shipped_map_and_plan_in_warehouse():
    here = os.path.dirname(os.path.abspath(__file__))
    yaml_path = os.path.join(here, '..', '..', 'physica_simulation', 'maps', 'warehouse.yaml')
    if not os.path.exists(yaml_path):
        pytest.skip('physica_simulation maps not found next to this package')
    m = OccupancyMap.from_yaml(yaml_path).downsample(2)
    # A shelf centre is occupied, the spawn point is free.
    assert m.static[m.world_to_cell(-5.0, 1.5)]
    assert not m.static[m.world_to_cell(-8.5, 0.0)]
    cost = m.cost_grid(0.3, 0.6)
    path = astar(cost, m.world_to_cell(-8.5, 0.0), m.world_to_cell(8.5, 3.0))
    assert path is not None
    length = sum(math.dist(a, b) for a, b in zip(path, path[1:])) * m.resolution
    assert 17.0 < length < 30.0


def test_read_pgm_with_comment(tmp_path):
    p = tmp_path / 'x.pgm'
    p.write_bytes(b'P5\n# hello\n3 2\n255\n' + bytes([0, 254, 0, 254, 254, 254]))
    img = read_pgm(str(p))
    assert img.shape == (2, 3) and img[0, 0] == 0 and img[1, 2] == 254


def test_hits_near_static_geometry_ignored():
    occ = np.zeros((20, 20), bool)
    occ[10, :] = True  # wall along row 10
    m = OccupancyMap(occ, 0.1, (0.0, 0.0))
    for _ in range(3):
        m.add_obstacle_points([(0.55, 1.25), (0.55, 1.65)], stamp=0.0)  # rows 12 (near) and 16 (far)
    assert not m.dynamic[12, 5]
    assert m.dynamic[16, 5]


def test_cv2_and_numpy_dilation_agree():
    from physica_autonomy.occupancy import _dilate_numpy
    rng = np.random.default_rng(1)
    mask = rng.random((60, 80)) > 0.97
    for r in (1, 3, 6):
        assert (dilate(mask, r) == _dilate_numpy(mask, r)).all()


def test_cost_grid_includes_dynamic_after_static_cache():
    m = OccupancyMap(np.zeros((20, 20), bool), 0.1, (0.0, 0.0))
    assert np.isfinite(m.cost_grid(0.2, 0.4)[10, 10])
    m.dynamic[10, 10] = True
    assert not np.isfinite(m.cost_grid(0.2, 0.4)[10, 10])
