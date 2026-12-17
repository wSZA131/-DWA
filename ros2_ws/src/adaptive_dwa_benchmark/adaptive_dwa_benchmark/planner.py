"""Grid A* used to produce the global reference shared by all local controllers.

Every variant in the benchmark follows the *same* reference path, so the
comparison isolates the behaviour of the local controller, exactly like in the
ROS 2 setup where NavFn/SmacPlanner2D provides the path for the plugin.
"""

from __future__ import annotations

import heapq
import math

import numpy as np

from .scenario import Grid

ROBOT_RADIUS = 0.22


def astar(
    grid: Grid,
    start: tuple[float, float],
    goal: tuple[float, float],
    clearance_margin: float = ROBOT_RADIUS,
) -> list[tuple[float, float]]:
    """A* on the inflated grid (``clearance_margin`` is kept for API symmetry)."""
    """8-connected A* on the occupancy grid, penalising cells close to walls."""
    nx, ny, res = grid.nx, grid.ny, grid.resolution
    blocked = grid.occupied | (grid.distance < clearance_margin)

    def to_cell(point):
        ix = int((point[0] - grid.min_x) / res)
        iy = int((point[1] - grid.min_y) / res)
        return min(max(ix, 0), nx - 1), min(max(iy, 0), ny - 1)

    start_cell = to_cell(start)
    goal_cell = to_cell(goal)
    if blocked[start_cell[1], start_cell[0]]:
        window = grid.distance[
            max(start_cell[1] - 10, 0):start_cell[1] + 11,
            max(start_cell[0] - 10, 0):start_cell[0] + 11]
        dy, dx = np.unravel_index(np.argmax(window), window.shape)
        start_cell = (max(start_cell[0] - 10, 0) + dx, max(start_cell[1] - 10, 0) + dy)

    neighbours = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, math.sqrt(2)), (1, -1, math.sqrt(2)),
        (-1, 1, math.sqrt(2)), (1, 1, math.sqrt(2)),
    ]

    open_heap: list[tuple[float, float, tuple[int, int]]] = [(0.0, 0.0, start_cell)]
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    cost_so_far = {start_cell: 0.0}
    visited = set()

    while open_heap:
        _, cost, cell = heapq.heappop(open_heap)
        if cell in visited:
            continue
        visited.add(cell)
        if cell == goal_cell:
            break
        cx, cy = cell
        for dx, dy, step in neighbours:
            nxt = (cx + dx, cy + dy)
            if not (0 <= nxt[0] < nx and 0 <= nxt[1] < ny):
                continue
            if blocked[nxt[1], nxt[0]]:
                continue
            clearance = grid.distance[nxt[1], nxt[0]]
            penalty = 1.0 + 1.5 * math.exp(-max(clearance - clearance_margin, 0.0) / 0.35)
            new_cost = cost_so_far[cell] + step * res * penalty
            if nxt not in cost_so_far or new_cost < cost_so_far[nxt]:
                cost_so_far[nxt] = new_cost
                priority = new_cost + math.hypot(goal_cell[0] - nxt[0], goal_cell[1] - nxt[1]) * res
                heapq.heappush(open_heap, (priority, new_cost, nxt))
                came_from[nxt] = cell

    if goal_cell not in came_from and goal_cell != start_cell:
        raise RuntimeError(f"no path from {start} to {goal} in {grid.scenario.name}")

    cells = [goal_cell]
    while cells[-1] != start_cell:
        cells.append(came_from[cells[-1]])
    cells.reverse()

    path = [(grid.min_x + (ix + 0.5) * res, grid.min_y + (iy + 0.5) * res) for ix, iy in cells]
    return _smooth(path, start, goal)


def _smooth(path: list[tuple[float, float]], start, goal) -> list[tuple[float, float]]:
    """Replace the raw grid path by its anchor points (coarse but sufficient)."""
    smoothed = [tuple(start)]
    for point in path:
        if math.hypot(point[0] - smoothed[-1][0], point[1] - smoothed[-1][1]) >= 0.25:
            smoothed.append(point)
    smoothed.append(tuple(goal))
    return smoothed
