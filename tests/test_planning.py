import math

import numpy as np
import pytest

from robot_nav.planning import (a_star, inflate, line_free, nearest_free_cell,
                                normalize_angle, shortcut_path)


def empty(n=20):
    return np.zeros((n, n), dtype=bool)


@pytest.mark.parametrize("a, expected", [
    (0.0, 0.0), (math.pi / 2, math.pi / 2),
    (3 * math.pi, -math.pi), (-3 * math.pi / 2, math.pi / 2),
])
def test_normalize_angle(a, expected):
    assert normalize_angle(a) == pytest.approx(expected)


def test_a_star_straight_line_on_empty_grid():
    path = a_star(empty(), (0, 0), (0, 9))
    assert path[0] == (0, 0) and path[-1] == (0, 9)
    assert len(path) == 10


def test_a_star_goes_around_wall():
    g = empty()
    g[0:15, 10] = True                      # wall with a gap at the bottom
    path = a_star(g, (2, 2), (2, 17))
    assert path is not None
    assert all(not g[r, c] for r, c in path)
    assert max(r for r, _ in path) >= 15    # had to pass through the gap


def test_a_star_returns_none_when_blocked():
    g = empty()
    g[:, 10] = True
    assert a_star(g, (5, 2), (5, 17)) is None


def test_a_star_does_not_cut_corners():
    g = empty(5)
    g[1, 2] = True
    g[2, 1] = True
    # the only diagonal (1,1)->(2,2) squeezes between two blocked cells
    path = a_star(g, (1, 1), (2, 2))
    for (r0, c0), (r1, c1) in zip(path, path[1:]):
        if r0 != r1 and c0 != c1:
            assert not g[r0, c1] and not g[r1, c0]


def test_nearest_free_cell():
    g = empty()
    g[5:8, 5:8] = True
    assert nearest_free_cell(g, (3, 3)) == (3, 3)
    r, c = nearest_free_cell(g, (6, 6))
    assert not g[r, c]
    assert max(abs(r - 6), abs(c - 6)) == 2


def test_inflate_disc():
    g = empty(21)
    g[10, 10] = True
    out = inflate(g, 3)
    assert out[10, 13] and out[13, 10]
    assert not out[13, 13]                  # outside the disc
    assert out.sum() == sum(1 for r in range(-3, 4) for c in range(-3, 4)
                            if r * r + c * c <= 9)
    assert inflate(g, 0).sum() == 1


def test_shortcut_path_collapses_free_staircase():
    g = empty()
    cells = a_star(g, (0, 0), (10, 15))
    short = shortcut_path(g, cells)
    assert short == [(0, 0), (10, 15)]
    assert line_free(g, *short)


def test_shortcut_path_keeps_detour():
    g = empty()
    g[0:15, 10] = True
    cells = a_star(g, (2, 2), (2, 17))
    short = shortcut_path(g, cells)
    assert 2 < len(short) < len(cells)
    for a, b in zip(short, short[1:]):
        assert line_free(g, a, b)
