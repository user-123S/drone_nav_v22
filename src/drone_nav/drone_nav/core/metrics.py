from __future__ import annotations

import csv
import math
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

CSV_FIELDS = [
    "experiment", "variant", "algorithm", "waypoint_tolerance", "safety_margin", "max_speed",
    "smoothing", "planned_length_m", "traveled_distance_m", "planning_time_ms",
    "expanded_cells", "replans", "straight_transitions", "diagonal_transitions", "turns",
    "mission_time_s", "min_distance_m", "mean_wp_error_m", "max_wp_error_m",
    "waypoints_reached", "success",
]


@dataclass
class MetricsCollector:
    min_step: float = 0.01
    traveled: float = 0.0
    min_distance: Optional[float] = None
    plans: List[Dict] = field(default_factory=list)
    waypoint_errors: List[float] = field(default_factory=list)
    replans: int = 0
    t_start: Optional[float] = None
    t_end: Optional[float] = None
    _last_pos: Optional[Tuple[float, float]] = None

    def add_position(self, x: float, y: float):
        if self._last_pos is not None:
            d = math.dist(self._last_pos, (x, y))
            if d < self.min_step:
                return
            self.traveled += d
        self._last_pos = (x, y)

    def add_range(self, r: Optional[float]):
        if r is None:
            return
        if self.min_distance is None or r < self.min_distance:
            self.min_distance = r

    def add_plan(self, stats: Dict):
        self.plans.append(stats)
        if stats.get("replan"):
            self.replans += 1

    def add_waypoint(self, error: float):
        self.waypoint_errors.append(error)

    def start(self, t: float):
        self.t_start = t

    def stop(self, t: float):
        self.t_end = t

    def summary(self, success: bool, extra: Optional[Dict] = None) -> Dict:
        found = [p for p in self.plans if p.get("found")]
        first = [p for p in found if not p.get("replan")]
        row = {
            "planned_length_m": round(sum(p.get("length_m", 0.0) for p in first), 3),
            "traveled_distance_m": round(self.traveled, 3),
            "planning_time_ms": round(sum(p.get("time_ms", 0.0) for p in found), 2),
            "expanded_cells": int(sum(p.get("expanded", 0) for p in found)),
            "replans": self.replans,
            "straight_transitions": int(sum(p.get("straight", 0) for p in first)),
            "diagonal_transitions": int(sum(p.get("diagonal", 0) for p in first)),
            "turns": int(sum(p.get("turns", 0) for p in first)),
            "mission_time_s": round((self.t_end - self.t_start), 2)
            if self.t_start is not None and self.t_end is not None else None,
            "min_distance_m": round(self.min_distance, 3) if self.min_distance is not None else None,
            "mean_wp_error_m": round(sum(self.waypoint_errors) / len(self.waypoint_errors), 4)
            if self.waypoint_errors else None,
            "max_wp_error_m": round(max(self.waypoint_errors), 4) if self.waypoint_errors else None,
            "waypoints_reached": len(self.waypoint_errors),
            "success": bool(success),
        }
        if extra:
            row.update(extra)
        return row


def append_csv(path: str, row: Dict, fields=CSV_FIELDS) -> None:
    new_file = not os.path.exists(path)
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        if new_file:
            writer.writeheader()
        writer.writerow(row)
