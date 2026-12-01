"""
path_finder.py - FIND the path (stage 1).

    start/goal (metres)  ->  A* on the inflated grid  ->  raw path (one point per cell)
                         ->  line-of-sight pruning    ->  turning-point waypoints

Integrated from path_planning/path_finder.py into ROS 2 custom_navigation.
"""

from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass

import numpy as np

from .map_loader import GridMap

SQRT2 = math.sqrt(2.0)


def octile(a, b):
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(dx, dy) + (SQRT2 - 1.0) * min(dx, dy)


def euclidean(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def chebyshev(a, b):
    return max(abs(a[0] - b[0]), abs(a[1] - b[1]))


HEURISTICS = {"octile": octile, "euclidean": euclidean, "chebyshev": chebyshev}

_MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
          (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2)]


class PlanningError(RuntimeError):
    """Raised when no path can be planned (bad start/goal, or no connection)."""


@dataclass
class PathResult:
    start_xy: tuple
    goal_xy: tuple
    raw_cells: list
    waypoint_cells: list
    raw_xy: np.ndarray
    waypoints_xy: np.ndarray
    nodes_expanded: int
    search_time: float


class PathFinder:
    """8-connected A* planner with Bresenham line-of-sight pruning."""

    def __init__(self, grid_map: GridMap, heuristic: str = "octile", prune_margin: int = 0):
        if heuristic not in HEURISTICS:
            raise ValueError(f"heuristic must be one of {list(HEURISTICS)}")
        self.map = grid_map
        self.h = HEURISTICS[heuristic]
        self.margin = prune_margin

    def find_path(self, start_xy: tuple, goal_xy: tuple, snap: bool = False) -> PathResult:
        gm = self.map
        cells = []
        exact_free = []
        for name, xy in (("Start", start_xy), ("Goal", goal_xy)):
            cell = gm.world_to_cell(*xy)
            was_free = gm.is_free_cell(*cell)
            if not was_free:
                reason = gm.why_blocked(*cell)
                if not snap:
                    raise PlanningError(f"{name} {tuple(round(v, 2) for v in xy)} is {reason}. "
                                        f"Pick another point or use --snap.")
                snapped = gm.nearest_traversable(*cell)
                if snapped is None:
                    raise PlanningError(f"{name} {tuple(round(v, 2) for v in xy)} is {reason} and no traversable cell exists.")
                cell = snapped
            cells.append(cell)
            exact_free.append(was_free)
        start, goal = cells

        t0 = time.perf_counter()
        raw_cells, expanded = self._astar(start, goal)
        dt = time.perf_counter() - t0
        if raw_cells is None:
            raise PlanningError("No path: start and goal are not connected "
                                "(a wall or a too-narrow gap separates them).")

        waypoint_cells = self.prune(raw_cells)
        raw_xy = np.array([gm.cell_to_world(r, c) for r, c in raw_cells], dtype=float)
        waypoints_xy = np.array([gm.cell_to_world(r, c) for r, c in waypoint_cells], dtype=float)

        start_out = tuple(float(v) for v in start_xy) if exact_free[0] else gm.cell_to_world(*start)
        goal_out = tuple(float(v) for v in goal_xy) if exact_free[1] else gm.cell_to_world(*goal)
        raw_xy[0] = start_out
        raw_xy[-1] = goal_out
        waypoints_xy[0] = start_out
        waypoints_xy[-1] = goal_out

        return PathResult(
            start_out,
            goal_out,
            raw_cells,
            waypoint_cells,
            raw_xy,
            waypoints_xy,
            expanded,
            dt,
        )

    def _astar(self, start: tuple, goal: tuple):
        free = self.map.traversable
        H, W = free.shape
        g_cost = np.full((H, W), np.inf)
        parent = np.full((H, W, 2), -1, dtype=np.int32)
        closed = np.zeros((H, W), dtype=bool)

        g_cost[start] = 0.0
        open_heap = [(self.h(start, goal), 0.0, start)]
        expanded = 0

        while open_heap:
            _, g, (r, c) = heapq.heappop(open_heap)
            if closed[r, c]:
                continue
            closed[r, c] = True
            expanded += 1

            if (r, c) == goal:
                path = [(r, c)]
                while (r, c) != start:
                    r, c = parent[r, c]
                    path.append((int(r), int(c)))
                return path[::-1], expanded

            for dr, dc, step in _MOVES:
                nr, nc = r + dr, c + dc
                if not (0 <= nr < H and 0 <= nc < W) or not free[nr, nc] or closed[nr, nc]:
                    continue
                if dr and dc and not (free[r + dr, c] and free[r, c + dc]):
                    continue
                ng = g + step
                if ng < g_cost[nr, nc]:
                    g_cost[nr, nc] = ng
                    parent[nr, nc] = (r, c)
                    heapq.heappush(open_heap, (ng + self.h((nr, nc), goal), ng, (nr, nc)))
        return None, expanded

    def prune(self, path: list) -> list:
        """Greedy line-of-sight pruning: keep only the cells where the path must turn."""
        if len(path) <= 2:
            return list(path)
        pruned, i = [path[0]], 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not self._line_of_sight(path[i], path[j]):
                j -= 1
            pruned.append(path[j])
            i = j
        return pruned

    def has_line_of_sight_world(self, a_xy: tuple, b_xy: tuple) -> bool:
        """Line-of-sight check between two world-frame (x, y) coordinates."""
        return self._line_of_sight(self.map.world_to_cell(*a_xy), self.map.world_to_cell(*b_xy))

    def _line_of_sight(self, a: tuple, b: tuple) -> bool:
        """True if every cell on the Bresenham line a->b is free."""
        gm, m = self.map, self.margin
        line = _bresenham(a, b)
        for k, (r, c) in enumerate(line):
            for dr in range(-m, m + 1):
                for dc in range(-m, m + 1):
                    if not gm.is_free_cell(r + dr, c + dc):
                        return False
            if k > 0:
                pr, pc = line[k - 1]
                if r != pr and c != pc and not (gm.is_free_cell(pr, c) and gm.is_free_cell(r, pc)):
                    return False
        return True


def _bresenham(a: tuple, b: tuple) -> list:
    """All grid cells on the segment a->b, endpoints included."""
    (r0, c0), (r1, c1) = a, b
    dr, dc = abs(r1 - r0), abs(c1 - c0)
    sr, sc = (1 if r1 > r0 else -1), (1 if c1 > c0 else -1)
    err, r, c, cells = dc - dr, r0, c0, []
    while True:
        cells.append((r, c))
        if (r, c) == (r1, c1):
            return cells
        e2 = 2 * err
        if e2 > -dr:
            err -= dr
            c += sc
        if e2 < dc:
            err += dc
            r += sr
