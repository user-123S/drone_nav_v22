from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple

import numpy as np

Point = Tuple[float, float]


def valid_ranges(ranges: Sequence[float], range_min: float, range_max: float):
    for i, r in enumerate(ranges):
        if math.isfinite(r) and range_min <= r <= range_max:
            yield i, r


def min_valid_range(ranges: Sequence[float], range_min: float,
                    range_max: float) -> Optional[float]:
    vals = [r for _, r in valid_ranges(ranges, range_min, range_max)]
    return min(vals) if vals else None


def scan_to_world(ranges: Sequence[float], angle_min: float, angle_increment: float,
                  pose_x: float, pose_y: float, yaw: float, range_min: float,
                  range_max: float) -> np.ndarray:
    idx, rs = [], []
    for i, r in valid_ranges(ranges, range_min, range_max):
        idx.append(i)
        rs.append(r)
    if not rs:
        return np.zeros((0, 2))
    a = angle_min + np.asarray(idx) * angle_increment + yaw
    rs = np.asarray(rs)
    return np.column_stack([pose_x + rs * np.cos(a), pose_y + rs * np.sin(a)])


def sample_path_ahead(path: Sequence[Point], pos: Point, start_index: int,
                      look_distance: float, step: float = 0.05):
    from drone_nav.core.velocity import closest_segment
    if len(path) < 2:
        return [(0.0, path[0][0], path[0][1])] if path else []
    i, t = closest_segment(path, pos, start_index)
    a, b = path[i], path[i + 1]
    cur = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
    samples, s = [], 0.0
    while s <= look_distance:
        samples.append((s, cur[0], cur[1]))
        remaining = step
        while remaining > 0:
            end = path[i + 1]
            d = math.dist(cur, end)
            if d >= remaining:
                k = remaining / d
                cur = (cur[0] + (end[0] - cur[0]) * k, cur[1] + (end[1] - cur[1]) * k)
                remaining = 0
            else:
                remaining -= d
                cur = end
                i += 1
                if i >= len(path) - 1:
                    samples.append((s + step - remaining, cur[0], cur[1]))
                    return samples
        s += step
    return samples


def obstacle_on_path(scan_points: np.ndarray, path_samples, clearance: float,
                     min_ahead: float = 0.0) -> Optional[float]:
    if len(scan_points) == 0 or not path_samples:
        return None
    for s, x, y in path_samples:
        if s < min_ahead:
            continue
        d2 = (scan_points[:, 0] - x) ** 2 + (scan_points[:, 1] - y) ** 2
        if float(d2.min()) < clearance * clearance:
            return s
    return None
