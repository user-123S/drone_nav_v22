import math

import pytest

from drone_nav.core.grid import build_costmap
from drone_nav.core.path_utils import count_transitions
from drone_nav.core.planners import ALGORITHMS, GridAStar, create_planner
from drone_nav.core.planners.heuristics import get_heuristic, manhattan, octile
from conftest import make_grid

SQRT2 = math.sqrt(2)


def test_octile_heuristic_values():
    assert octile(0, 0) == 0
    assert octile(3, 0) == 3
    assert math.isclose(octile(3, 3), 3 * SQRT2)
    assert math.isclose(octile(5, 2), 3 + 2 * SQRT2)
    assert manhattan(3, 4) == 7


def test_unknown_heuristic():
    with pytest.raises(ValueError):
        get_heuristic("chebyshev")


def test_variant_b_is_astar_octile_8_neighbors():
    p = create_planner("B")
    assert isinstance(p, GridAStar)
    assert p.neighbors == 8 and p.heuristic_name == "octile" and p.weight == 1.0


def test_factory_all_codes_and_overrides():
    for code in ALGORITHMS:
        assert create_planner(code) is not None
    assert create_planner("D").weight == 0.0
    assert create_planner("b", weight=1.5).weight == 1.5
    assert create_planner("B", neighbors=4, heuristic="manhattan").neighbors == 4
    with pytest.raises(ValueError):
        create_planner("Z")
    with pytest.raises(ValueError):
        GridAStar(neighbors=6)
    with pytest.raises(ValueError):
        GridAStar(weight=-1)


def test_open_grid_diagonal_path_is_optimal(open_costmap):
    res = create_planner("B").plan(open_costmap, (0, 0), (5, 8))
    assert res.found
    assert res.cells[0] == (0, 0) and res.cells[-1] == (5, 8)
    assert math.isclose(res.cost, 3 + 5 * SQRT2)
    straight, diag = count_transitions(res.cells)
    assert (straight, diag) == (3, 5)


def test_astar_expands_fewer_cells_than_dijkstra(wall_costmap):
    a = create_planner("B").plan(wall_costmap, (0, 2), (0, 12))
    d = create_planner("D").plan(wall_costmap, (0, 2), (0, 12))
    assert a.found and d.found
    assert math.isclose(a.cost, d.cost)
    assert a.expanded < d.expanded


def test_weighted_astar_not_better_than_optimal(wall_costmap):
    a = create_planner("B").plan(wall_costmap, (0, 2), (0, 12))
    c = create_planner("C").plan(wall_costmap, (0, 2), (0, 12))
    assert c.found
    assert c.cost >= a.cost - 1e-9
    assert c.cost <= 1.5 * a.cost + 1e-9
    assert c.expanded <= a.expanded


def test_four_neighbors_has_no_diagonals(open_costmap):
    res = create_planner("A").plan(open_costmap, (0, 0), (4, 4))
    straight, diag = count_transitions(res.cells)
    assert diag == 0 and straight == 8


def test_path_goes_around_wall(wall_costmap):
    res = create_planner("B").plan(wall_costmap, (0, 2), (0, 12))
    assert res.found
    assert all(not wall_costmap.blocked[c] for c in res.cells)
    assert max(r for r, _ in res.cells) >= 12


def test_no_corner_cutting():
    g = make_grid([".#", "#."])
    cm = build_costmap(g, 0.0)
    res = create_planner("B").plan(cm, (0, 0), (1, 1))
    assert not res.found


def test_no_corner_cutting_single_obstacle():
    g = make_grid(["..", "#."])
    cm = build_costmap(g, 0.0)
    res = create_planner("B").plan(cm, (0, 0), (1, 1))
    assert res.found
    assert res.cells == [(0, 0), (0, 1), (1, 1)]


def test_no_path_when_goal_enclosed():
    g = make_grid([".....", ".###.", ".#.#.", ".###.", "....."])
    cm = build_costmap(g, 0.0)
    res = create_planner("B").plan(cm, (0, 0), (2, 2))
    assert not res.found
    assert "заборон" in res.message or "не знайдено" in res.message


def test_no_path_separated_regions():
    g = make_grid(["..#..", "..#..", "..#.."])
    res = create_planner("B").plan(build_costmap(g, 0.0), (0, 0), (0, 4))
    assert not res.found and res.expanded > 0


def test_start_goal_validation(open_costmap):
    p = create_planner("B")
    assert not p.plan(open_costmap, (-1, 0), (3, 3)).found
    assert not p.plan(open_costmap, (0, 0), (100, 3)).found
    g = make_grid(["#.."])
    cm = build_costmap(g, 0.0)
    assert "старт" in p.plan(cm, (0, 0), (0, 2)).message


def test_start_equals_goal(open_costmap):
    res = create_planner("B").plan(open_costmap, (3, 3), (3, 3))
    assert res.found and res.cells == [(3, 3)] and res.cost == 0


def test_unknown_cells_are_avoided_when_cheaper():
    rows = ["." * 9, "." * 9, "?" * 9, "." * 9]
    rows = ["........."] + ["...???..."] * 3 + ["........."]
    cm = build_costmap(make_grid(rows), 0.0, allow_unknown=True, unknown_cost=10.0)
    res = create_planner("B").plan(cm, (2, 0), (2, 8))
    assert res.found
    assert all(cm.cost[c] == 1.0 for c in res.cells)
