from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

FREE = 0
OCCUPIED = 100
UNKNOWN = -1

Cell = Tuple[int, int]


@dataclass
class GridMap:
    data: np.ndarray
    resolution: float
    origin_x: float = 0.0
    origin_y: float = 0.0

    @classmethod
    def from_flat(cls, flat: Sequence[int], width: int, height: int,
                  resolution: float, origin_x: float = 0.0,
                  origin_y: float = 0.0) -> "GridMap":
        if width <= 0 or height <= 0:
            raise ValueError("Розмір карти має бути додатним")
        if len(flat) != width * height:
            raise ValueError("Довжина масиву не відповідає розміру карти")
        if resolution <= 0:
            raise ValueError("Роздільність має бути додатною")
        arr = np.asarray(flat, dtype=np.int16).reshape(height, width)
        return cls(arr, float(resolution), float(origin_x), float(origin_y))

    @property
    def height(self) -> int:
        return int(self.data.shape[0])

    @property
    def width(self) -> int:
        return int(self.data.shape[1])

    def world_to_cell(self, x: float, y: float) -> Cell:
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        return row, col

    def cell_to_world(self, cell: Cell) -> Tuple[float, float]:
        row, col = cell
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def in_bounds(self, cell: Cell) -> bool:
        row, col = cell
        return 0 <= row < self.height and 0 <= col < self.width


def disk_offsets(radius_cells: int):
    r = int(radius_cells)
    offs = []
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc <= r * r:
                offs.append((dr, dc))
    return offs


def dilate(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    if radius_cells <= 0:
        return mask.copy()
    h, w = mask.shape
    out = mask.copy()
    for dr, dc in disk_offsets(radius_cells):
        if dr == 0 and dc == 0:
            continue
        src_r0, src_r1 = max(0, -dr), min(h, h - dr)
        src_c0, src_c1 = max(0, -dc), min(w, w - dc)
        if src_r0 >= src_r1 or src_c0 >= src_c1:
            continue
        out[src_r0 + dr:src_r1 + dr, src_c0 + dc:src_c1 + dc] |= \
            mask[src_r0:src_r1, src_c0:src_c1]
    return out


@dataclass
class CostMap:
    blocked: np.ndarray
    cost: np.ndarray
    grid: GridMap

    @property
    def shape(self):
        return self.blocked.shape

    def in_bounds(self, cell: Cell) -> bool:
        return self.grid.in_bounds(cell)

    def is_free(self, cell: Cell) -> bool:
        return self.in_bounds(cell) and not bool(self.blocked[cell])


def build_costmap(grid: GridMap, safety_margin: float,
                  occupied_threshold: int = 50, allow_unknown: bool = True,
                  unknown_cost: float = 3.0) -> CostMap:
    if safety_margin < 0:
        raise ValueError("Безпечний відступ не може бути від'ємним")
    occupied = grid.data >= occupied_threshold
    radius_cells = int(math.ceil(safety_margin / grid.resolution))
    blocked = dilate(occupied, radius_cells)
    unknown = grid.data < 0
    cost = np.ones(grid.data.shape, dtype=float)
    if allow_unknown:
        cost[unknown] = float(unknown_cost)
    else:
        blocked = blocked | unknown
    return CostMap(blocked=blocked, cost=cost, grid=grid)


def nearest_free_cell(costmap: CostMap, cell: Cell,
                      max_radius: int = 30) -> Optional[Cell]:
    if costmap.is_free(cell):
        return cell
    r0, c0 = cell
    for radius in range(1, max_radius + 1):
        best = None
        best_d = None
        for dr in range(-radius, radius + 1):
            for dc in (-radius, radius) if abs(dr) != radius else range(-radius, radius + 1):
                cand = (r0 + dr, c0 + dc)
                if costmap.is_free(cand):
                    d = dr * dr + dc * dc
                    if best_d is None or d < best_d:
                        best, best_d = cand, d
        if best is not None:
            return best
    return None


def mark_points(grid: GridMap, points, value: int = OCCUPIED) -> GridMap:
    data = grid.data.copy()
    for x, y in points:
        r, c = grid.world_to_cell(float(x), float(y))
        if 0 <= r < grid.height and 0 <= c < grid.width:
            data[r, c] = value
    return GridMap(data, grid.resolution, grid.origin_x, grid.origin_y)
