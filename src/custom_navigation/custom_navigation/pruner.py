"""Bresenham Line-of-Sight (LOS) greedy waypoint pruner for A* grid paths."""

from __future__ import annotations

from typing import List, Tuple

from .grid_map import GridMap


def has_line_of_sight(
    grid_map: GridMap, r0: int, c0: int, r1: int, c1: int
) -> bool:
    """Supercover Bresenham visibility check over the inflated grid."""
    if not (grid_map.is_free(r0, c0) and grid_map.is_free(r1, c1)):
        return False

    dr = abs(r1 - r0)
    dc = abs(c1 - c0)
    sr = 1 if r1 >= r0 else -1
    sc = 1 if c1 >= c0 else -1

    r, c = r0, c0
    err = dr - dc

    while True:
        if not grid_map.is_free(r, c):
            return False
        if r == r1 and c == c1:
            return True

        e2 = 2 * err
        step_r = e2 > -dc
        step_c = e2 < dr
        # Check orthogonal intermediate cells on diagonal moves to prevent corner clipping
        if step_r and step_c:
            if not (grid_map.is_free(r + sr, c) and grid_map.is_free(r, c + sc)):
                return False
        if step_r:
            err -= dc
            r += sr
        if step_c:
            err += dr
            c += sc


class WaypointPruner:
    """Reduces dense A* paths to minimal obstacle-free line-of-sight waypoints."""

    @staticmethod
    def prune_world(
        grid_map: GridMap, world_path: List[Tuple[float, float]]
    ) -> List[Tuple[float, float]]:
        if len(world_path) <= 2:
            return list(world_path)

        pruned: List[Tuple[float, float]] = [world_path[0]]
        anchor = 0
        n = len(world_path)

        while anchor < n - 1:
            ar, ac = grid_map.world_to_grid(*world_path[anchor])
            chosen = anchor + 1
            for cand in range(n - 1, anchor + 1, -1):
                cr, cc = grid_map.world_to_grid(*world_path[cand])
                if has_line_of_sight(grid_map, ar, ac, cr, cc):
                    chosen = cand
                    break
            pruned.append(world_path[chosen])
            anchor = chosen

        return pruned
