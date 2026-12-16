from __future__ import annotations

import heapq
import math
import time

from drone_nav.core.grid import Cell, CostMap
from drone_nav.core.planners.base import PlanResult, Planner
from drone_nav.core.planners.heuristics import get_heuristic

SQRT2 = math.sqrt(2.0)
MOVES_4 = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0)]
MOVES_DIAG = [(-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2)]


class GridAStar(Planner):
    def __init__(self, neighbors: int = 8, heuristic: str = "octile",
                 weight: float = 1.0, name: str = "A*"):
        if neighbors not in (4, 8):
            raise ValueError("Підтримуються лише 4 або 8 сусідів")
        if weight < 0:
            raise ValueError("Вага евристики не може бути від'ємною")
        self.neighbors = neighbors
        self.heuristic_name = heuristic
        self.h = get_heuristic(heuristic)
        self.weight = float(weight)
        self.name = name
        self.moves = MOVES_4 + (MOVES_DIAG if neighbors == 8 else [])

    def plan(self, costmap: CostMap, start: Cell, goal: Cell) -> PlanResult:
        t0 = time.perf_counter()
        if not costmap.in_bounds(start) or not costmap.in_bounds(goal):
            return PlanResult(False, message="старт або ціль поза картою",
                              time_ms=(time.perf_counter() - t0) * 1000)
        if not costmap.is_free(start):
            return PlanResult(False, message="старт у забороненій зоні",
                              time_ms=(time.perf_counter() - t0) * 1000)
        if not costmap.is_free(goal):
            return PlanResult(False, message="ціль у забороненій зоні",
                              time_ms=(time.perf_counter() - t0) * 1000)

        blocked = costmap.blocked
        cost_mult = costmap.cost
        h_rows, w_cols = blocked.shape
        gr, gc = goal
        w, hfun = self.weight, self.h

        g = {start: 0.0}
        parent = {start: None}
        closed = set()
        counter = 0
        open_heap = [(w * hfun(abs(start[1] - gc), abs(start[0] - gr)), counter, start)]
        expanded = 0

        while open_heap:
            _, _, cur = heapq.heappop(open_heap)
            if cur in closed:
                continue
            closed.add(cur)
            expanded += 1
            if cur == goal:
                path = []
                node = cur
                while node is not None:
                    path.append(node)
                    node = parent[node]
                path.reverse()
                return PlanResult(True, path, g[cur], expanded,
                                  (time.perf_counter() - t0) * 1000, "ok")
            r, c = cur
            gcur = g[cur]
            for dr, dc, step in self.moves:
                nr, nc = r + dr, c + dc
                if nr < 0 or nc < 0 or nr >= h_rows or nc >= w_cols:
                    continue
                if blocked[nr, nc]:
                    continue
                if dr != 0 and dc != 0:
                    if blocked[r + dr, c] or blocked[r, c + dc]:
                        continue
                nxt = (nr, nc)
                if nxt in closed:
                    continue
                ng = gcur + step * cost_mult[nr, nc]
                if ng < g.get(nxt, math.inf):
                    g[nxt] = ng
                    parent[nxt] = cur
                    counter += 1
                    f = ng + w * hfun(abs(nc - gc), abs(nr - gr))
                    heapq.heappush(open_heap, (f, counter, nxt))

        return PlanResult(False, expanded=expanded, message="шлях не знайдено",
                          time_ms=(time.perf_counter() - t0) * 1000)
