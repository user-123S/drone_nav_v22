from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List

from drone_nav.core.grid import Cell, CostMap


@dataclass
class PlanResult:
    found: bool
    cells: List[Cell] = field(default_factory=list)
    cost: float = float("inf")
    expanded: int = 0
    time_ms: float = 0.0
    message: str = ""


class Planner(ABC):
    name: str = "planner"

    @abstractmethod
    def plan(self, costmap: CostMap, start: Cell, goal: Cell) -> PlanResult:
        raise NotImplementedError
