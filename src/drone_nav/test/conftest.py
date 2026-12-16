import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from drone_nav.core.grid import GridMap, build_costmap


def make_grid(rows, resolution=1.0):
    lut = {".": 0, "#": 100, "?": -1}
    data = np.array([[lut[ch] for ch in row] for row in rows], dtype=np.int16)
    return GridMap(data, resolution, 0.0, 0.0)


@pytest.fixture
def open_costmap():
    grid = make_grid(["." * 20] * 20)
    return build_costmap(grid, 0.0)


@pytest.fixture
def wall_costmap():
    rows = ["." * 15 for _ in range(15)]
    rows = [list(r) for r in rows]
    for r in range(0, 12):
        rows[r][7] = "#"
    grid = make_grid(["".join(r) for r in rows])
    return build_costmap(grid, 0.0)
