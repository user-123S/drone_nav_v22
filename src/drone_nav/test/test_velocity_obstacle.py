import math

import pytest

import numpy as np

from drone_nav.core.obstacle import (min_valid_range, obstacle_on_path, sample_path_ahead,
                                   scan_to_world)
from drone_nav.core.velocity import (FollowerParams, clamp_norm, closest_segment,
                                     compute_velocity, heading, lookahead_point,
                                     map_to_ap_command, speed_limit, world_to_body,
                                     yaw_from_quaternion)

P = FollowerParams(max_speed=0.7, min_speed=0.1, slowdown_radius=1.0, lookahead=0.6)


def test_params_validation():
    P.validate()
    with pytest.raises(ValueError):
        FollowerParams(max_speed=0.1, min_speed=0.5).validate()
    with pytest.raises(ValueError):
        FollowerParams(lookahead=0).validate()


def test_speed_limit_profile_fr7():
    assert speed_limit(5.0, P) == pytest.approx(0.7)
    assert speed_limit(0.5, P) == pytest.approx(0.35)
    assert speed_limit(0.01, P) == pytest.approx(0.1)


def test_speed_never_exceeds_max():
    path = [(0, 0), (10, 0)]
    for x in [0, 1, 3, 5, 8, 9.5]:
        vx, vy, _ = compute_velocity((x, 0.0), path, (10, 0), P)
        assert math.hypot(vx, vy) <= 0.7 + 1e-9


def test_lookahead_point_on_straight_and_corner():
    path = [(0, 0), (2, 0), (2, 2)]
    pt, idx = lookahead_point(path, (0.5, 0.1), 0.6)
    assert pt == pytest.approx((1.1, 0.0)) and idx == 0
    pt, idx = lookahead_point(path, (1.8, 0.0), 0.6)
    assert pt == pytest.approx((2.0, 0.4))
    assert idx == 0
    pt, _ = lookahead_point(path, (2.0, 1.9), 0.6)
    assert pt == pytest.approx((2.0, 2.0))
    assert lookahead_point([(1, 1)], (0, 0), 0.6)[0] == (1, 1)
    with pytest.raises(ValueError):
        lookahead_point([], (0, 0), 0.6)


def test_closest_segment_forward_only():
    path = [(0, 0), (1, 0), (2, 0), (3, 0)]
    assert closest_segment(path, (2.5, 0.2))[0] == 2
    assert closest_segment(path, (0.1, 0.0), start_index=1)[0] == 1


def test_compute_velocity_direction():
    vx, vy, _ = compute_velocity((0, 0), [(0, 0), (0, 5)], (0, 5), P)
    assert vx == pytest.approx(0, abs=1e-9) and vy > 0
    assert compute_velocity((1, 1), [(1, 1)], (1, 1), P)[:2] == (0.0, 0.0)


def test_frame_conversions():
    bx, by = world_to_body(1.0, 0.0, math.pi / 2)
    assert bx == pytest.approx(0) and by == pytest.approx(-1)
    assert yaw_from_quaternion(0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)) == \
        pytest.approx(math.pi / 2)
    assert clamp_norm(3, 4, 1.0) == pytest.approx((0.6, 0.8))
    assert clamp_norm(0.1, 0, 1.0) == (0.1, 0)
    assert heading(0, 0) is None and heading(0, 1) == pytest.approx(math.pi / 2)


def test_map_to_ap_command_compensates_axis_convention():
    for vx, vy in [(1.0, 0.0), (0.0, 1.0), (-0.6, 0.3)]:
        cx, cy = map_to_ap_command(vx, vy, 90.0)
        assert (cy, -cx) == pytest.approx((vx, vy))
    assert map_to_ap_command(0.5, -0.2, 0.0) == pytest.approx((0.5, -0.2))
    assert math.hypot(*map_to_ap_command(0.3, 0.4, 90.0)) == pytest.approx(0.5)


def test_min_valid_range_filters_invalid():
    assert min_valid_range([float("inf"), 0.01, 2.0, float("nan"), 1.5], 0.1, 10) == 1.5
    assert min_valid_range([float("inf")], 0.1, 10) is None


def test_scan_to_world_rotation_and_filter():
    ranges = [1.0, float("inf"), 2.0, 0.01]
    pts = scan_to_world(ranges, 0.0, math.pi / 2, 1.0, 1.0, math.pi / 2, 0.05, 10.0)
    assert pts.shape == (2, 2)
    assert pts[0] == pytest.approx([1.0, 2.0])
    assert pts[1] == pytest.approx([1.0, -1.0])
    assert scan_to_world([float("inf")], 0, 1, 0, 0, 0, 0.1, 5).shape == (0, 2)


def test_sample_path_ahead_follows_corner():
    path = [(0, 0), (0.5, 0), (0.5, 1)]
    smp = sample_path_ahead(path, (0.0, 0.0), 0, 0.8, step=0.1)
    assert smp[0][0] == 0.0 and smp[0][1:] == pytest.approx((0.0, 0.0))
    assert smp[-1][1:] == pytest.approx((0.5, 0.3), abs=1e-6)
    assert sample_path_ahead([(1, 1)], (0, 0), 0, 1.0) == [(0.0, 1, 1)]
    assert sample_path_ahead([], (0, 0), 0, 1.0) == []
    short = sample_path_ahead([(0, 0), (0.2, 0)], (0, 0), 0, 1.0, step=0.1)
    assert short[-1][1:] == pytest.approx((0.2, 0.0))


def test_obstacle_on_path_detects_new_obstacle_ahead():
    smp = sample_path_ahead([(0, 0), (2, 0)], (0, 0), 0, 0.8, step=0.05)
    pts = np.array([[0.6, 0.1]])
    assert obstacle_on_path(pts, smp, 0.3) == pytest.approx(0.4, abs=0.06)


def test_obstacle_beside_or_behind_path_is_ignored():
    smp = sample_path_ahead([(0, 0), (2, 0)], (0, 0), 0, 0.8, step=0.05)
    assert obstacle_on_path(np.array([[0.5, 0.7]]), smp, 0.3) is None
    assert obstacle_on_path(np.array([[-0.4, 0.0]]), smp, 0.3, min_ahead=0.05) is None
    assert obstacle_on_path(np.array([[1.5, 0.0]]), smp, 0.3) is None
    assert obstacle_on_path(np.zeros((0, 2)), smp, 0.3) is None


def test_segment_index_does_not_run_ahead_on_short_segments():
    path = [(0, 0), (0.3, 0), (0.6, 0), (0.6, 0.3), (0.6, 0.6), (3, 0.6)]
    _, _, idx = compute_velocity((0.05, 0.0), path, path[-1], P, 0)
    assert idx == 0
    _, _, idx = compute_velocity((0.58, 0.1), path, path[-1], P, idx)
    assert idx == 2


def test_reaches_max_speed_in_middle_of_path():
    vx, vy, _ = compute_velocity((1.0, 0.0), [(0, 0), (5, 0)], (5, 0), P)
    assert math.hypot(vx, vy) == pytest.approx(0.7)
