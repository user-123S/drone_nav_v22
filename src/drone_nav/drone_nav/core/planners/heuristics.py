import math

SQRT2 = math.sqrt(2.0)


def manhattan(dx: float, dy: float) -> float:
    return dx + dy


def octile(dx: float, dy: float) -> float:
    return (dx + dy) + (SQRT2 - 2.0) * min(dx, dy)


def euclidean(dx: float, dy: float) -> float:
    return math.hypot(dx, dy)


def zero(dx: float, dy: float) -> float:
    return 0.0


HEURISTICS = {
    "manhattan": manhattan,
    "octile": octile,
    "diagonal": octile,
    "euclidean": euclidean,
    "none": zero,
    "zero": zero,
}


def get_heuristic(name: str):
    try:
        return HEURISTICS[name.lower()]
    except KeyError:
        raise ValueError(f"Невідома евристика: {name}") from None
