"""8-connected A* / Informed-A* path planner over inflated OccupancyGrid maps."""

from __future__ import annotations

import heapq
import math
from typing import Dict, List, Optional, Tuple

from .grid_map import GridMap

SQRT2 = math.sqrt(2.0)
NEIGHBORS_8: Tuple[Tuple[int, int, float], ...] = (
    (-1, 0, 1.0),
    (1, 0, 1.0),
    (0, -1, 1.0),
    (0, 1, 1.0),
    (-1, -1, SQRT2),
    (-1, 1, SQRT2),
    (1, -1, SQRT2),
    (1, 1, SQRT2),
)


def octile_distance(r0: int, c0: int, r1: int, c1: int) -> float:
    dr = abs(r1 - r0)
    dc = abs(c1 - c0)
    return SQRT2 * min(dr, dc) + abs(dr - dc)


class AStarPlanner:
    """8-connected A* planner with diagonal corner-cut guard and clearance bias."""

    def __init__(self, clearance_weight: float = 0.25, clearance_margin_m: float = 0.65) -> None:
        self.clearance_weight = float(clearance_weight)
        self.clearance_margin_m = float(clearance_margin_m)

    def plan_grid(
        self,
        grid_map: GridMap,
        start: Tuple[int, int],
        goal: Tuple[int, int],
        snap_radius_cells: int = 20,
    ) -> Optional[List[Tuple[int, int]]]:
        """Compute grid path from start to goal, snapping endpoints if inside inflation margin."""
        s = start if grid_map.is_free(*start) else grid_map.nearest_free_cell(*start, snap_radius_cells)
        g = goal if grid_map.is_free(*goal) else grid_map.nearest_free_cell(*goal, snap_radius_cells)
        if s is None or g is None:
            return None
        if s == g:
            return [s]

        g_score: Dict[Tuple[int, int], float] = {s: 0.0}
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
        heap: List[Tuple[float, float, Tuple[int, int]]] = [
            (octile_distance(*s, *g), 0.0, s)
        ]
        closed = set()
        clearance_grid = grid_map.clearance_m
        margin = self.clearance_margin_m
        weight = self.clearance_weight

        while heap:
            _f, curr_g, curr = heapq.heappop(heap)
            if curr in closed:
                continue
            if curr == g:
                path = [curr]
                while curr in came_from:
                    curr = came_from[curr]
                    path.append(curr)
                path.reverse()
                return path
            closed.add(curr)

            cr, cc = curr
            for dr, dc, step_cost in NEIGHBORS_8:
                nr, nc = cr + dr, cc + dc
                if not grid_map.is_free(nr, nc):
                    continue
                # Prevent squeezing diagonally between two corner-touching obstacles
                if dr != 0 and dc != 0:
                    if not (grid_map.is_free(cr + dr, cc) and grid_map.is_free(cr, cc + dc)):
                        continue

                neighbor = (nr, nc)
                if neighbor in closed:
                    continue

                penalty = 0.0
                if weight > 0.0 and margin > 0.0:
                    clr = float(clearance_grid[nr, nc])
                    if clr < margin:
                        penalty = weight * ((margin - clr) / margin)

                tentative_g = curr_g + step_cost + penalty
                if tentative_g < g_score.get(neighbor, math.inf):
                    came_from[neighbor] = curr
                    g_score[neighbor] = tentative_g
                    h = octile_distance(nr, nc, g[0], g[1])
                    heapq.heappush(heap, (tentative_g + h, tentative_g, neighbor))

        return None

    def plan_world(
        self,
        grid_map: GridMap,
        start_xy: Tuple[float, float],
        goal_xy: Tuple[float, float],
        snap_radius_cells: int = 20,
    ) -> Optional[List[Tuple[float, float]]]:
        """Plan in world coordinates (meters), preserving exact start and goal coordinates."""
        start_rc = grid_map.world_to_grid(*start_xy)
        goal_rc = grid_map.world_to_grid(*goal_xy)
        grid_path = self.plan_grid(grid_map, start_rc, goal_rc, snap_radius_cells=snap_radius_cells)
        if not grid_path:
            return None

        world_path = [grid_map.grid_to_world(r, c) for r, c in grid_path]
        if grid_map.is_free(*start_rc):
            world_path[0] = (float(start_xy[0]), float(start_xy[1]))
        if grid_map.is_free(*goal_rc):
            world_path[-1] = (float(goal_xy[0]), float(goal_xy[1]))
        return world_path
