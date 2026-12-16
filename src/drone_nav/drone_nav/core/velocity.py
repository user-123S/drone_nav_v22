from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

Point = Tuple[float, float]


@dataclass
class FollowerParams:
    max_speed: float = 0.7
    min_speed: float = 0.1
    slowdown_radius: float = 1.0
    lookahead: float = 0.6

    def validate(self):
        if self.max_speed <= 0 or self.min_speed < 0 or self.min_speed > self.max_speed:
            raise ValueError("Некоректні межі швидкості")
        if self.slowdown_radius <= 0 or self.lookahead <= 0:
            raise ValueError("Радіус гальмування і lookahead мають бути додатними")


def _project(p: Point, a: Point, b: Point) -> Tuple[float, Point]:
    ax, ay = a
    bx, by = b
    vx, vy = bx - ax, by - ay
    seg2 = vx * vx + vy * vy
    if seg2 == 0:
        return 0.0, a
    t = max(0.0, min(1.0, ((p[0] - ax) * vx + (p[1] - ay) * vy) / seg2))
    return t, (ax + t * vx, ay + t * vy)


def closest_segment(path: Sequence[Point], pos: Point, start_index: int = 0) -> Tuple[int, float]:
    best_i, best_t, best_d = start_index, 0.0, math.inf
    for i in range(start_index, len(path) - 1):
        t, proj = _project(pos, path[i], path[i + 1])
        d = math.dist(pos, proj)
        if d < best_d:
            best_i, best_t, best_d = i, t, d
    return best_i, best_t


def lookahead_point(path: Sequence[Point], pos: Point, lookahead: float,
                    start_index: int = 0) -> Tuple[Point, int]:
    if not path:
        raise ValueError("Порожній шлях")
    if len(path) == 1:
        return path[0], 0
    drone_seg, t = closest_segment(path, pos, start_index)
    i = drone_seg
    a, b = path[i], path[i + 1]
    cur = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
    remaining = lookahead
    while True:
        seg_end = path[i + 1]
        d = math.dist(cur, seg_end)
        if d >= remaining:
            k = remaining / d if d > 0 else 0.0
            return (cur[0] + (seg_end[0] - cur[0]) * k,
                    cur[1] + (seg_end[1] - cur[1]) * k), drone_seg
        remaining -= d
        cur = seg_end
        i += 1
        if i >= len(path) - 1:
            return path[-1], drone_seg


def speed_limit(dist_to_goal: float, params: FollowerParams) -> float:
    v = params.max_speed * min(1.0, dist_to_goal / params.slowdown_radius)
    return max(params.min_speed, min(params.max_speed, v))


def compute_velocity(pos: Point, path: Sequence[Point], goal: Point,
                     params: FollowerParams, start_index: int = 0) -> Tuple[float, float, int]:
    target, idx = lookahead_point(path, pos, params.lookahead, start_index)
    dx, dy = target[0] - pos[0], target[1] - pos[1]
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        return 0.0, 0.0, idx
    v = speed_limit(math.dist(pos, goal), params)
    if target == tuple(path[-1]):
        v = min(v, max(params.min_speed, dist))
    return dx / dist * v, dy / dist * v, idx


def world_to_body(vx: float, vy: float, yaw: float) -> Tuple[float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx + s * vy, -s * vx + c * vy


def map_to_ap_command(vx: float, vy: float, rotation_deg: float) -> Tuple[float, float]:
    a = math.radians(rotation_deg)
    c, s = math.cos(a), math.sin(a)
    return c * vx - s * vy, s * vx + c * vy


def clamp_norm(vx: float, vy: float, limit: float) -> Tuple[float, float]:
    n = math.hypot(vx, vy)
    if n <= limit or n == 0:
        return vx, vy
    return vx / n * limit, vy / n * limit


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def heading(vx: float, vy: float) -> Optional[float]:
    if abs(vx) < 1e-9 and abs(vy) < 1e-9:
        return None
    return math.atan2(vy, vx)
