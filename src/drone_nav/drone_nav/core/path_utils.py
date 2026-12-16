from __future__ import annotations

import math
from typing import List, Sequence, Tuple

from drone_nav.core.grid import Cell, CostMap, GridMap

Point = Tuple[float, float]
SMOOTHING_MODES = ("none", "one", "until_stable")


def cells_to_points(grid: GridMap, cells: Sequence[Cell]) -> List[Point]:
    return [grid.cell_to_world(c) for c in cells]


def count_transitions(cells: Sequence[Cell]) -> Tuple[int, int]:
    straight = diagonal = 0
    for (r0, c0), (r1, c1) in zip(cells, cells[1:]):
        dr, dc = abs(r1 - r0), abs(c1 - c0)
        if dr + dc == 1:
            straight += 1
        elif dr == 1 and dc == 1:
            diagonal += 1
        else:
            raise ValueError("Клітини шляху не є сусідніми")
    return straight, diagonal


def prune_collinear(cells: Sequence[Cell]) -> List[Cell]:
    if len(cells) <= 2:
        return list(cells)
    out = [cells[0]]
    for prev, cur, nxt in zip(cells, cells[1:], cells[2:]):
        d1 = (cur[0] - prev[0], cur[1] - prev[1])
        d2 = (nxt[0] - cur[0], nxt[1] - cur[1])
        if d1[0] * d2[1] - d1[1] * d2[0] != 0 or d1[0] * d2[0] + d1[1] * d2[1] < 0:
            out.append(cur)
    out.append(cells[-1])
    return out


def line_of_sight(costmap: CostMap, a: Cell, b: Cell, step: float = 0.25) -> bool:
    (r0, c0), (r1, c1) = a, b
    dist = math.hypot(r1 - r0, c1 - c0)
    n = max(1, int(math.ceil(dist / step)))
    for i in range(n + 1):
        t = i / n
        r = r0 + 0.5 + (r1 - r0) * t
        c = c0 + 0.5 + (c1 - c0) * t
        cell = (int(math.floor(r)), int(math.floor(c)))
        if not costmap.is_free(cell):
            return False
    return True


def _smooth_pass(costmap: CostMap, cells: List[Cell]) -> List[Cell]:
    if len(cells) <= 2:
        return list(cells)
    out = [cells[0]]
    i = 1
    while i < len(cells) - 1:
        if line_of_sight(costmap, out[-1], cells[i + 1]):
            i += 1
            continue
        out.append(cells[i])
        i += 1
    out.append(cells[-1])
    return out


def smooth_path(costmap: CostMap, cells: Sequence[Cell], mode: str = "until_stable",
                max_iterations: int = 50) -> List[Cell]:
    if mode not in SMOOTHING_MODES:
        raise ValueError(f"Невідомий режим згладжування: {mode}")
    path = prune_collinear(cells)
    if mode == "none":
        return path
    if mode == "one":
        return _smooth_pass(costmap, path)
    for _ in range(max_iterations):
        new = _smooth_pass(costmap, path)
        if len(new) == len(path):
            return new
        path = new
    return path


def path_length(points: Sequence[Point]) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def count_turns(points: Sequence[Point], min_angle_deg: float = 5.0) -> int:
    turns = 0
    for a, b, c in zip(points, points[1:], points[2:]):
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        d = abs((h2 - h1 + math.pi) % (2 * math.pi) - math.pi)
        if math.degrees(d) >= min_angle_deg:
            turns += 1
    return turns


def path_is_blocked(costmap: CostMap, cells: Sequence[Cell], from_index: int = 0) -> bool:
    remaining = list(cells[from_index:])
    if not remaining:
        return False
    if len(remaining) == 1:
        return not costmap.is_free(remaining[0])
    return any(not line_of_sight(costmap, a, b) for a, b in zip(remaining, remaining[1:]))
