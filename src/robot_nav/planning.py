"""Grid-based path planning: A*, C-space inflation and path shortcutting.

Pure NumPy / stdlib — no simulator or GUI dependencies, so this module is
unit-tested in isolation (see ``tests/test_planning.py``).

Grids are boolean ``numpy`` arrays indexed ``[row, col]`` where ``True`` means
occupied.
"""

import heapq
import math

import numpy as np

SQRT2 = 1.4142


def normalize_angle(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def a_star(grid, start, goal):
    """8-connected A* with a Euclidean heuristic.

    Diagonal moves are rejected when either adjacent cardinal cell is blocked,
    so the path never cuts through an inflated corner.

    Returns a list of ``(row, col)`` cells from ``start`` to ``goal`` or
    ``None`` if no path exists.
    """
    rows, cols = grid.shape

    def in_bounds(r, c):
        return 0 <= r < rows and 0 <= c < cols

    if not in_bounds(*start) or not in_bounds(*goal):
        return None
    neighbors = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                 (-1, -1, SQRT2), (-1, 1, SQRT2),
                 (1, -1, SQRT2), (1, 1, SQRT2)]
    open_heap = [(0.0, start)]
    came_from = {}
    g_score = {start: 0.0}
    visited = set()
    while open_heap:
        _, current = heapq.heappop(open_heap)
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return path
        if current in visited:
            continue
        visited.add(current)
        for dr, dc, cost in neighbors:
            nr, nc = current[0] + dr, current[1] + dc
            if not in_bounds(nr, nc) or grid[nr, nc]:
                continue
            if dr != 0 and dc != 0:
                if grid[current[0], nc] or grid[nr, current[1]]:
                    continue
            tentative = g_score[current] + cost
            if tentative < g_score.get((nr, nc), float("inf")):
                came_from[(nr, nc)] = current
                g_score[(nr, nc)] = tentative
                f = tentative + math.hypot(nr - goal[0], nc - goal[1])
                heapq.heappush(open_heap, (f, (nr, nc)))
    return None


def nearest_free_cell(grid, cell, max_radius=40):
    """Ring search for the closest free cell (used when start/goal is blocked)."""
    r0, c0 = cell
    rows, cols = grid.shape
    if 0 <= r0 < rows and 0 <= c0 < cols and not grid[r0, c0]:
        return cell
    for rad in range(1, max_radius + 1):
        for dr in range(-rad, rad + 1):
            for dc in (-rad, rad):
                for (r, c) in ((r0 + dr, c0 + dc), (r0 + dc, c0 + dr)):
                    if 0 <= r < rows and 0 <= c < cols and not grid[r, c]:
                        return (r, c)
    return None


def line_free(grid, a, b):
    """True if the straight segment between cells ``a`` and ``b`` is free."""
    n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) * 2 + 1
    for k in range(n + 1):
        t = k / n
        r = int(round(a[0] + (b[0] - a[0]) * t))
        c = int(round(a[1] + (b[1] - a[1]) * t))
        if grid[r, c]:
            return False
    return True


def shortcut_path(grid, cells):
    """Greedy line-of-sight smoothing: replace the cell staircase with the
    longest collision-free straight segments."""
    if len(cells) < 3:
        return cells
    out = [cells[0]]
    i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not line_free(grid, cells[i], cells[j]):
            j -= 1
        out.append(cells[j])
        i = j
    return out


def inflate(grid, radius_cells):
    """Dilate every occupied cell by a disc of ``radius_cells`` (C-space)."""
    if radius_cells <= 0:
        return grid.copy()
    out = grid.copy()
    rr = radius_cells
    for dr in range(-rr, rr + 1):
        for dc in range(-rr, rr + 1):
            if dr * dr + dc * dc > rr * rr or (dr == 0 and dc == 0):
                continue
            shifted = np.zeros_like(grid)
            src_r = slice(max(0, -dr), grid.shape[0] - max(0, dr))
            dst_r = slice(max(0, dr), grid.shape[0] - max(0, -dr))
            src_c = slice(max(0, -dc), grid.shape[1] - max(0, dc))
            dst_c = slice(max(0, dc), grid.shape[1] - max(0, -dc))
            shifted[dst_r, dst_c] = grid[src_r, src_c]
            out |= shifted
    return out
