import math

import pytest

from drone_nav.core.mission import (WaypointTracker, compute_targets, load_route,
                                    waypoint_error)

R08_DX = [5.8, 8.2, 7.0, 5.2, 4.0]
R08_DY = [1.4, 0.5, -0.4, -1.1, -0.1]


def test_load_route_r08():
    route = load_route(R08_DX, R08_DY)
    assert len(route) == 5 and route[0] == (5.8, 1.4)


@pytest.mark.parametrize("dx,dy", [([1, 2, 3], [1, 2, 3]), ([1, 2, 3, 4], [1, 2, 3]),
                                   ([1, 2, 3, float("nan")], [0, 0, 0, 0])])
def test_load_route_invalid(dx, dy):
    with pytest.raises(ValueError):
        load_route(dx, dy)


def test_compute_targets_formula_3_4_minus():
    targets = compute_targets(1.0, 2.0, load_route(R08_DX, R08_DY), sign=-1.0)
    assert targets[0] == pytest.approx((1.0 - 5.8, 2.0 - 1.4))
    assert targets[2] == pytest.approx((1.0 - 7.0, 2.0 + 0.4))


def test_compute_targets_plus_and_invalid_sign():
    assert compute_targets(0, 0, [(1, 1)], sign=1.0) == [(1, 1)]
    with pytest.raises(ValueError):
        compute_targets(0, 0, [(1, 1)], sign=2.0)


def test_waypoint_error_formula_8():
    assert waypoint_error((3.0, 4.0), (0.0, 0.0)) == 5.0
    assert waypoint_error((1.0, 1.0), (1.0, 1.0)) == 0.0


def test_tracker_requires_hold_time():
    t = WaypointTracker([(0, 0), (5, 0)], tolerance=0.2, hold_time=0.5)
    assert not t.update((0.1, 0.0), now=0.0)
    assert not t.update((0.1, 0.0), now=0.3)
    assert t.update((0.1, 0.0), now=0.6)
    assert t.results[0].error == pytest.approx(0.1)
    t.advance()
    assert t.current == (5, 0) and t.is_last


def test_tracker_resets_when_leaving_zone():
    t = WaypointTracker([(0, 0)], tolerance=0.2, hold_time=0.5)
    t.update((0.1, 0), 0.0)
    t.update((0.5, 0), 0.3)
    assert not t.update((0.1, 0), 0.6)
    assert t.update((0.1, 0), 1.2)


@pytest.mark.parametrize("tol,expected", [(0.10, False), (0.20, True), (0.40, True)])
def test_tracker_tolerance_research_values(tol, expected):
    t = WaypointTracker([(0, 0)], tolerance=tol, hold_time=0.0)
    assert t.update((0.15, 0.0), 0.0) is expected


def test_tracker_boundary_and_done():
    t = WaypointTracker([(0, 0)], tolerance=0.2, hold_time=0.0)
    assert t.update((0.2, 0.0), 0.0)
    t.advance()
    assert t.done and t.current is None
    assert not t.update((0, 0), 1.0)


def test_tracker_invalid():
    with pytest.raises(ValueError):
        WaypointTracker([(0, 0)], tolerance=0)
    with pytest.raises(ValueError):
        WaypointTracker([], tolerance=0.2)


def test_route_straight_length_lower_bound():
    pts = [(0.0, 0.0)] + compute_targets(0, 0, load_route(R08_DX, R08_DY))
    length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    assert length == pytest.approx(13.52, abs=0.01)
