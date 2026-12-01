"""OccupancyGrid representation, obstacle inflation, and world<->grid coordinate transforms."""

from __future__ import annotations

import math
from collections import deque
from typing import Iterable, Optional, Tuple

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt


def _circular_kernel(radius_cells: int) -> np.ndarray:
    if radius_cells <= 0:
        return np.ones((1, 1), dtype=bool)
    y, x = np.ogrid[-radius_cells : radius_cells + 1, -radius_cells : radius_cells + 1]
    return (x * x + y * y) <= (radius_cells * radius_cells)


class GridMap:
    """2D inflated occupancy grid matching ROS nav_msgs/OccupancyGrid row-major layout."""

    def __init__(
        self,
        raw_grid: np.ndarray,
        resolution: float,
        origin_x: float,
        origin_y: float,
        inflation_radius_m: float = 0.30,
        occupied_thresh: int = 50,
        treat_unknown_as_occupied: bool = False,
    ) -> None:
        if raw_grid.ndim != 2:
            raise ValueError(f"Expected 2D occupancy array, got shape {raw_grid.shape}")
        if resolution <= 0.0:
            raise ValueError(f"Map resolution must be positive, got {resolution}")

        self.raw_grid = raw_grid
        self.height, self.width = raw_grid.shape
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.inflation_radius_m = float(inflation_radius_m)

        occupied = raw_grid >= int(occupied_thresh)
        if treat_unknown_as_occupied:
            occupied = occupied | (raw_grid < 0)
        self.raw_obstacles: np.ndarray = occupied

        inflation_cells = max(0, int(math.ceil(self.inflation_radius_m / self.resolution)))
        if inflation_cells > 0:
            self.inflated: np.ndarray = binary_dilation(
                self.raw_obstacles, structure=_circular_kernel(inflation_cells)
            )
        else:
            self.inflated = self.raw_obstacles.copy()

        # Euclidean distance (meters) from each cell to nearest raw obstacle
        self.clearance_m: np.ndarray = distance_transform_edt(~self.raw_obstacles) * self.resolution

    @classmethod
    def from_occupancy_data(
        cls,
        data: Iterable[int],
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
        inflation_radius_m: float = 0.30,
        occupied_thresh: int = 50,
        treat_unknown_as_occupied: bool = False,
    ) -> "GridMap":
        arr = np.asarray(data, dtype=np.int16).reshape((int(height), int(width)))
        return cls(
            arr,
            resolution=resolution,
            origin_x=origin_x,
            origin_y=origin_y,
            inflation_radius_m=inflation_radius_m,
            occupied_thresh=occupied_thresh,
            treat_unknown_as_occupied=treat_unknown_as_occupied,
        )

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.height and 0 <= col < self.width

    def is_free(self, row: int, col: int) -> bool:
        return self.in_bounds(row, col) and not bool(self.inflated[row, col])

    def world_to_grid(self, wx: float, wy: float) -> Tuple[int, int]:
        col = int(math.floor((wx - self.origin_x) / self.resolution))
        row = int(math.floor((wy - self.origin_y) / self.resolution))
        return row, col

    def grid_to_world(self, row: int, col: int) -> Tuple[float, float]:
        wx = self.origin_x + (col + 0.5) * self.resolution
        wy = self.origin_y + (row + 0.5) * self.resolution
        return wx, wy

    def nearest_free_cell(
        self, row: int, col: int, max_radius_cells: int = 25
    ) -> Optional[Tuple[int, int]]:
        """BFS outward from (row, col) to locate the nearest non-inflated free cell."""
        r0 = max(0, min(self.height - 1, row))
        c0 = max(0, min(self.width - 1, col))
        if self.is_free(r0, c0):
            return (r0, c0)

        visited = {(r0, c0)}
        queue: deque[Tuple[int, int, int]] = deque([(r0, c0, 0)])
        while queue:
            r, c, dist = queue.popleft()
            if dist >= max_radius_cells:
                continue
            for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
                nr, nc = r + dr, c + dc
                if not self.in_bounds(nr, nc) or (nr, nc) in visited:
                    continue
                if self.is_free(nr, nc):
                    return (nr, nc)
                visited.add((nr, nc))
                queue.append((nr, nc, dist + 1))
        return None
