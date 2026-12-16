from drone_nav.core.planners.base import PlanResult, Planner
from drone_nav.core.planners.grid_astar import GridAStar

ALGORITHMS = {
    "A": ("A*", "manhattan", 4, 1.0),
    "B": ("A*", "octile", 8, 1.0),
    "C": ("Weighted A*", "octile", 8, 1.5),
    "D": ("Dijkstra", "none", 8, 0.0),
}


def create_planner(algorithm: str = "B", neighbors: int = 0,
                   heuristic: str = "", weight: float = -1.0) -> Planner:
    code = algorithm.upper()
    if code not in ALGORITHMS:
        raise ValueError(f"Невідомий код алгоритму: {algorithm}")
    name, h, n, w = ALGORITHMS[code]
    if neighbors:
        n = int(neighbors)
    if heuristic:
        h = heuristic
    if weight >= 0:
        w = float(weight)
    if h in ("none", "zero"):
        w = 0.0
    return GridAStar(neighbors=n, heuristic=h, weight=w, name=f"{name} ({code})")


__all__ = ["ALGORITHMS", "GridAStar", "PlanResult", "Planner", "create_planner"]
