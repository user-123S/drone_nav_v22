import math

import pytest

from drone_nav.core.grid import build_costmap
from drone_nav.core.path_utils import (cells_to_points, count_transitions, count_turns,
                                       line_of_sight, path_is_blocked, path_length,
                                       prune_collinear, smooth_path)
from drone_nav.core.planners import create_planner
from conftest import make_grid


def test_count_transitions_and_error():
    assert count_transitions([(0, 0), (0, 1), (1, 2), (2, 2)]) == (2, 1)
    with pytest.raises(ValueError):
        count_transitions([(0, 0), (0, 2)])


def test_prune_collinear_keeps_corners():
    cells = [(0, 0), (0, 1), (0, 2), (1, 3), (2, 4), (3, 4)]
    assert prune_collinear(cells) == [(0, 0), (0, 2), (2, 4), (3, 4)]
    assert prune_collinear([(0, 0), (0, 1)]) == [(0, 0), (0, 1)]


def test_line_of_sight(wall_costmap):
    assert line_of_sight(wall_costmap, (0, 0), (0, 6))
    assert not line_of_sight(wall_costmap, (0, 0), (0, 10))
    assert line_of_sight(wall_costmap, (13, 0), (13, 14))


def test_smoothing_modes_reduce_points(wall_costmap):
    res = create_planner("B").plan(wall_costmap, (0, 2), (0, 12))
    none = smooth_path(wall_costmap, res.cells, "none")
    one = smooth_path(wall_costmap, res.cells, "one")
    full = smooth_path(wall_costmap, res.cells, "until_stable")
    assert len(full) <= len(one) <= len(none) < len(res.cells)
    assert full[0] == res.cells[0] and full[-1] == res.cells[-1]
    for a, b in zip(full, full[1:]):
        assert line_of_sight(wall_costmap, a, b)


def test_smoothing_on_open_grid_gives_straight_line(open_costmap):
    res = create_planner("B").plan(open_costmap, (0, 0), (5, 12))
    assert smooth_path(open_costmap, res.cells) == [(0, 0), (5, 12)]


def test_smoothing_invalid_mode(open_costmap):
    with pytest.raises(ValueError):
        smooth_path(open_costmap, [(0, 0), (1, 1)], "spline")


def test_path_length_and_points():
    g = make_grid(["...."], resolution=0.5)
    pts = cells_to_points(g, [(0, 0), (0, 3)])
    assert pts[0] == (0.25, 0.25)
    assert math.isclose(path_length(pts), 1.5)
    assert path_length([(0, 0)]) == 0


def test_count_turns():
    assert count_turns([(0, 0), (1, 0), (2, 0)]) == 0
    assert count_turns([(0, 0), (1, 0), (1, 1), (2, 1)]) == 2
    assert count_turns([(0, 0), (1, 0), (2, 0.01)], min_angle_deg=5) == 0


def test_path_is_blocked_after_new_obstacle():
    rows = ["." * 10 for _ in range(5)]
    cm = build_costmap(make_grid(rows), 0.0)
    path = [(2, 0), (2, 9)]
    assert not path_is_blocked(cm, path)
    rows[2] = "....#....."
    cm2 = build_costmap(make_grid(rows), 0.0)
    assert path_is_blocked(cm2, path)
    assert not path_is_blocked(cm2, [], 0)
    assert path_is_blocked(cm2, [(2, 4)])
