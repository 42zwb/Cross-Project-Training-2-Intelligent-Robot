"""No wrapping at the edge, corner cutting, or changes to path costs."""
import math

import numpy as np
import pytest
from fleet_control.geometry import Grid


def test_border_route_and_lexicographic_tie():
    grid = Grid(np.zeros((3, 5)), 1., (0., 0.))
    ok = np.ones((3, 5), bool)
    ok[1, 2] = False
    left, right = grid.point((1, 0)), grid.point((1, 4))
    cost, path = grid.astar(left, right, ok)
    assert cost == pytest.approx(2 + 2*math.sqrt(2))
    assert path == [grid.point(c) for c in [(1, 0), (0, 1), (0, 2), (0, 3), (1, 4)]]
    assert grid.astar(left, right, ok, cost_only=True) == cost
    ok[:, 2] = False
    assert grid.astar(left, right, ok) is None
    assert grid.astar(left, right, ok, cost_only=True) is None


def test_diagonal_needs_both_free_neighbors_and_cannot_wrap_rows():
    grid = Grid(np.zeros((2, 2)), 1., (0., 0.))
    start, end = grid.point((0, 1)), grid.point((1, 0))
    ok = np.array([[False, True], [True, False]])
    assert grid.astar(start, end, ok) is None
    ok[0, 0] = True
    assert grid.astar(start, end, ok)[0] == 2.
    assert grid.astar(start, start, ok) == (0., [start])
    with pytest.raises(ValueError):
        grid.astar(start, end, ok[:1])
