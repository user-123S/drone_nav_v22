import math

import numpy as np
import pytest

from drone_nav.core.grid import (GridMap, build_costmap, dilate, disk_offsets, mark_points,
                                 nearest_free_cell)
from conftest import make_grid


def test_world_to_cell_formula_5_6():
    g = GridMap(np.zeros((10, 10), np.int16), 0.05, origin_x=-1.0, origin_y=-2.0)
    assert g.world_to_cell(-1.0, -2.0) == (0, 0)
    assert g.world_to_cell(-0.951, -1.999) == (0, 0)
    assert g.world_to_cell(-0.949, -1.94) == (1, 1)
    assert g.world_to_cell(-1.01, -2.0) == (0, -1)


def test_cell_to_world_is_cell_center_and_roundtrip():
    g = GridMap(np.zeros((40, 40), np.int16), 0.05, 1.0, 2.0)
    x, y = g.cell_to_world((3, 7))
    assert math.isclose(x, 1.0 + 7.5 * 0.05)
    assert math.isclose(y, 2.0 + 3.5 * 0.05)
    assert g.world_to_cell(x, y) == (3, 7)


def test_from_flat_validation():
    g = GridMap.from_flat([0, 100, -1, 0, 0, 0], width=3, height=2, resolution=0.1)
    assert g.width == 3 and g.height == 2
    assert g.data[0, 1] == 100
    with pytest.raises(ValueError):
        GridMap.from_flat([0, 0], width=3, height=2, resolution=0.1)
    with pytest.raises(ValueError):
        GridMap.from_flat([0] * 6, width=3, height=2, resolution=0.0)
    with pytest.raises(ValueError):
        GridMap.from_flat([], width=0, height=0, resolution=0.1)


def test_in_bounds():
    g = make_grid(["...", "..."])
    assert g.in_bounds((1, 2))
    assert not g.in_bounds((2, 0))
    assert not g.in_bounds((0, -1))


def test_disk_offsets_counts():
    assert disk_offsets(0) == [(0, 0)]
    assert len(disk_offsets(1)) == 5
    assert len(disk_offsets(2)) == 13


def test_dilate_single_cell_radius_2():
    m = np.zeros((9, 9), bool)
    m[4, 4] = True
    d = dilate(m, 2)
    assert d.sum() == 13
    assert d[4, 6] and d[2, 4] and not d[2, 2]
    assert dilate(m, 0).sum() == 1


def test_dilate_at_border_does_not_crash():
    m = np.zeros((5, 5), bool)
    m[0, 0] = True
    d = dilate(m, 3)
    assert d[0, 3] and d[3, 0]


def test_costmap_inflation_uses_safety_margin():
    rows = ["." * 21 for _ in range(21)]
    rows[10] = "." * 10 + "#" + "." * 10
    g = make_grid(rows, resolution=0.1)
    cm = build_costmap(g, safety_margin=0.7)
    assert cm.blocked[10, 10 + 7]
    assert not cm.blocked[10, 10 + 8]
    assert cm.blocked[10 - 7, 10]


def test_costmap_unknown_cells():
    g = make_grid([".?#"])
    cm = build_costmap(g, 0.0, allow_unknown=True, unknown_cost=3.0)
    assert not cm.blocked[0, 1] and cm.cost[0, 1] == 3.0
    assert cm.blocked[0, 2]
    cm2 = build_costmap(g, 0.0, allow_unknown=False)
    assert cm2.blocked[0, 1]


def test_costmap_negative_margin_rejected():
    with pytest.raises(ValueError):
        build_costmap(make_grid(["..."]), -0.1)


def test_nearest_free_cell():
    g = make_grid(["#####", "#####", "##.##"])
    cm = build_costmap(g, 0.0)
    assert nearest_free_cell(cm, (2, 2)) == (2, 2)
    assert nearest_free_cell(cm, (0, 2)) == (2, 2)
    full = build_costmap(make_grid(["###"]), 0.0)
    assert nearest_free_cell(full, (0, 1), max_radius=3) is None


def test_mark_points_does_not_modify_original():
    g = make_grid(["....", "...."], resolution=0.5)
    g2 = mark_points(g, [(0.6, 0.1), (100.0, 100.0), (-1.0, 0.0)])
    assert g2.data[0, 1] == 100
    assert g.data[0, 1] == 0
    assert int((g2.data == 100).sum()) == 1
