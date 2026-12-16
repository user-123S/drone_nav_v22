from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

Point = Tuple[float, float]

MIN_WAYPOINTS = 4


def load_route(dx: Sequence[float], dy: Sequence[float]) -> List[Point]:
    if len(dx) != len(dy):
        raise ValueError("Кількість dx і dy не збігається")
    if len(dx) < MIN_WAYPOINTS:
        raise ValueError(f"Маршрут має містити щонайменше {MIN_WAYPOINTS} точки")
    route = []
    for x, y in zip(dx, dy):
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("Координати точки мають бути скінченними числами")
        route.append((float(x), float(y)))
    return route


def compute_targets(x0: float, y0: float, offsets: Sequence[Point],
                    sign: float = -1.0) -> List[Point]:
    if sign not in (-1.0, 1.0):
        raise ValueError("sign має бути -1 або 1")
    return [(x0 + sign * dx, y0 + sign * dy) for dx, dy in offsets]


def waypoint_error(actual: Point, target: Point) -> float:
    return math.hypot(actual[0] - target[0], actual[1] - target[1])


@dataclass
class WaypointResult:
    index: int
    target: Point
    actual: Point
    error: float
    time: float


@dataclass
class WaypointTracker:
    targets: List[Point]
    tolerance: float = 0.20
    hold_time: float = 0.5
    index: int = 0
    results: List[WaypointResult] = field(default_factory=list)
    _inside_since: Optional[float] = None

    def __post_init__(self):
        if self.tolerance <= 0:
            raise ValueError("Допуск має бути додатним")
        if not self.targets:
            raise ValueError("Порожній список цілей")

    @property
    def done(self) -> bool:
        return self.index >= len(self.targets)

    @property
    def current(self) -> Optional[Point]:
        return None if self.done else self.targets[self.index]

    @property
    def is_last(self) -> bool:
        return self.index == len(self.targets) - 1

    def update(self, position: Point, now: float) -> bool:
        if self.done:
            return False
        err = waypoint_error(position, self.current)
        if err > self.tolerance:
            self._inside_since = None
            return False
        if self._inside_since is None:
            self._inside_since = now
        if now - self._inside_since >= self.hold_time:
            self.results.append(WaypointResult(self.index, self.current,
                                               (position[0], position[1]), err, now))
            return True
        return False

    def advance(self):
        self.index += 1
        self._inside_since = None
