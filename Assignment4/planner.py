"""Reusable four-connected A* planner ported from Assignment 3."""

from __future__ import annotations

import heapq
from collections import deque
from typing import Iterable
import numpy as np

Cell = tuple[int, int]


def prescribed_map() -> np.ndarray:
    """Return a fresh copy of the 16 x 16 Assignment 4 original grid."""
    grid = np.ones((16, 16), dtype=np.uint8)
    grid[1:15, 1] = 0
    grid[1:15, 14] = 0
    grid[1, 1:15] = 0
    grid[4, 1:15] = 0
    grid[8, 1:15] = 0
    return grid


def apply_obstacle(grid: np.ndarray, scenario: str) -> np.ndarray:
    """Apply B2 or B3 to a fresh original map.

    B2 blocks the lower and middle crossings. B3 blocks the lower and upper
    crossings. Names follow the Figure 8 geometry, independent of the brief's
    historical checklist numbering.
    """
    updated = grid.copy()
    name = scenario.upper().replace("-", "")
    if name in {"B2", "LOWERMIDDLE", "CASE2", "2"}:
        updated[8, 7:9] = 1
        updated[4, 7:9] = 1
    elif name in {"B3", "LOWERUPPER", "CASE3", "3"}:
        updated[8, 7:9] = 1
        updated[1, 7:9] = 1
    elif name not in {"ORIGINAL", "0", "1", "BASE"}:
        raise ValueError("Scenario must be ORIGINAL, B2 or B3")
    return updated


def manhattan(a: Cell, b: Cell) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar(grid: np.ndarray, start: Cell, goal: Cell) -> tuple[bool, list[Cell], str]:
    """Find a route using heapq A*, Von Neumann moves and unit costs."""
    rows, cols = grid.shape
    valid, reason = validate_endpoint(grid, start, goal)
    if not valid:
        return False, [], reason

    open_heap: list[tuple[int, int, int, int, int]] = []
    start_h = manhattan(start, goal)
    heapq.heappush(open_heap, (start_h, 0, -0, start[0], start[1]))
    g_score = {start: 0}
    parent: dict[Cell, Cell] = {}

    while open_heap:
        f, g, negative_g, r, c = heapq.heappop(open_heap)
        current = (r, c)
        if g != g_score.get(current):
            continue
        if current == goal:
            path = [goal]
            while path[-1] != start:
                path.append(parent[path[-1]])
            path.reverse()
            return True, path, "Route found"

        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            neighbour = (nr, nc)
            if not (0 <= nr < rows and 0 <= nc < cols) or grid[nr, nc] != 0:
                continue
            tentative = g + 1
            if tentative < g_score.get(neighbour, 10**9):
                g_score[neighbour] = tentative
                parent[neighbour] = current
                h = manhattan(neighbour, goal)
                heapq.heappush(open_heap, (tentative + h, tentative, -tentative, nr, nc))

    return False, [], "No route reaches the goal"


def validate_endpoint(grid: np.ndarray, start: Cell, goal: Cell) -> tuple[bool, str]:
    for name, point in (("start", start), ("goal", goal)):
        if not isinstance(point, tuple) or len(point) != 2:
            return False, f"Invalid {name}"
        r, c = point
        if not isinstance(r, int) or not isinstance(c, int):
            return False, f"Invalid {name} coordinates"
        if not (0 <= r < grid.shape[0] and 0 <= c < grid.shape[1]):
            return False, f"{name.title()} is outside the grid"
        if grid[r, c] != 0:
            return False, f"{name.title()} is blocked"
    return True, "Endpoints valid"


def validate_route(grid: np.ndarray, path: Iterable[Cell], start: Cell, goal: Cell) -> tuple[bool, str]:
    route = list(path)
    if len(route) < 1:
        return False, "Path is empty"
    if route[0] != start:
        return False, "Path does not start at S"
    if route[-1] != goal:
        return False, "Path does not end at G"
    for r, c in route:
        if not (0 <= r < grid.shape[0] and 0 <= c < grid.shape[1]):
            return False, "Path leaves the grid"
        if grid[r, c] != 0:
            return False, "Path goes through a blocked cell"
    costs = []
    for first, second in zip(route, route[1:]):
        cost = abs(second[0] - first[0]) + abs(second[1] - first[1])
        costs.append(cost)
        if cost != 1:
            return False, "Path uses a diagonal or multi-cell step"
    return True, "Route valid"


def route_cost(path: list[Cell]) -> int:
    return max(0, len(path) - 1)


def bfs(grid: np.ndarray, start: Cell, goal: Cell) -> tuple[bool, list[Cell]]:
    """Independent BFS reference for optimality tests."""
    valid, _ = validate_endpoint(grid, start, goal)
    if not valid:
        return False, []
    queue = deque([start])
    parent = {start: None}
    while queue:
        current = queue.popleft()
        if current == goal:
            path = [goal]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return True, path[::-1]
        r, c = current
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nxt = (r + dr, c + dc)
            if 0 <= nxt[0] < grid.shape[0] and 0 <= nxt[1] < grid.shape[1]:
                if grid[nxt] == 0 and nxt not in parent:
                    parent[nxt] = current
                    queue.append(nxt)
    return False, []
