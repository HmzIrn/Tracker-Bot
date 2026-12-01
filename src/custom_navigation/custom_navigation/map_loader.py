"""
map_loader.py - load a ROS2 map (YAML+PGM or live OccupancyGrid) as an inflated occupancy grid.

Integrated from path_planning/map_loader.py into ROS 2 custom_navigation.
"""

from __future__ import annotations

import glob
import math
import os
import warnings
from dataclasses import dataclass
from typing import Iterable, Optional, Tuple

import numpy as np
from scipy import ndimage


@dataclass
class GridMap:
    occupied: np.ndarray       # bool [H, W]  black cells (walls, obstacles)
    free: np.ndarray           # bool [H, W]  white cells
    unknown: np.ndarray        # bool [H, W]  grey cells (never scanned)
    traversable: np.ndarray    # bool [H, W]  free AND far enough from obstacles
    resolution: float          # metres per cell
    origin: tuple              # (x, y, yaw) of the lower-left corner of the map
    inflation_radius: float    # robot_radius + safety_margin, metres

    # ---- size ------------------------------------------------------------
    @property
    def height(self) -> int:
        return self.occupied.shape[0]

    @property
    def width(self) -> int:
        return self.occupied.shape[1]

    @property
    def extent(self) -> list:
        """[xmin, xmax, ymin, ymax] in metres (for matplotlib imshow)."""
        x0, y0 = self.origin[0], self.origin[1]
        return [x0, x0 + self.width * self.resolution,
                y0, y0 + self.height * self.resolution]

    # ---- coordinate conversion ---------------------------------------------
    # Image row 0 is the TOP of the map (largest y). Conversions use cell centres.
    def world_to_cell(self, x: float, y: float) -> Tuple[int, int]:
        col = int(math.floor((x - self.origin[0]) / self.resolution))
        row = self.height - 1 - int(math.floor((y - self.origin[1]) / self.resolution))
        return row, col

    def cell_to_world(self, row: float, col: float) -> Tuple[float, float]:
        x = self.origin[0] + (col + 0.5) * self.resolution
        y = self.origin[1] + (self.height - row - 0.5) * self.resolution
        return x, y

    # ---- queries -----------------------------------------------------------
    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.height and 0 <= col < self.width

    def is_free_cell(self, row: int, col: int) -> bool:
        """True if the robot CENTRE may be in this cell (in bounds + inflated map free)."""
        return self.in_bounds(row, col) and bool(self.traversable[row, col])

    def is_free_world(self, x: float, y: float) -> bool:
        return self.is_free_cell(*self.world_to_cell(x, y))

    def why_blocked(self, row: int, col: int) -> str:
        """Human-readable reason a cell cannot be used (for error messages)."""
        if not self.in_bounds(row, col):
            x0, x1, y0, y1 = self.extent
            return (f"outside the map (map covers x in [{x0:.2f}, {x1:.2f}], "
                    f"y in [{y0:.2f}, {y1:.2f}] m)")
        if self.occupied[row, col]:
            return "on a wall or obstacle"
        if self.unknown[row, col]:
            return "in unknown (grey) space - outside the walls or inside an obstacle"
        if not self.traversable[row, col]:
            return (f"too close to an obstacle (the robot centre must stay at least "
                    f"{self.inflation_radius:.2f} m away from walls)")
        return "free"

    def nearest_traversable(self, row: int, col: int) -> Optional[Tuple[int, int]]:
        """Closest usable cell to (row, col) - used when snapping a bad start/goal."""
        if not np.any(self.traversable):
            return None
        _, idx = ndimage.distance_transform_edt(~self.traversable, return_indices=True)
        r = int(np.clip(row, 0, self.height - 1))
        c = int(np.clip(col, 0, self.width - 1))
        return int(idx[0][r, c]), int(idx[1][r, c])


def _inflate_traversable(
    free: np.ndarray,
    resolution: float,
    robot_radius: float,
    safety_margin: float,
) -> Tuple[np.ndarray, float]:
    """Compute circular Euclidean inflation from free-space mask."""
    padded = np.pad(free, 1, constant_values=False)
    dist = ndimage.distance_transform_edt(padded)[1:-1, 1:-1] * resolution
    inflation = float(robot_radius) + float(safety_margin)
    traversable = free & (dist >= inflation + 0.5 * resolution)
    return traversable, inflation


def from_occupancy_data(
    data: Iterable[int],
    width: int,
    height: int,
    resolution: float,
    origin_x: float,
    origin_y: float,
    robot_radius: float = 0.22,
    safety_margin: float = 0.03,
    occupied_thresh: int = 50,
    treat_unknown_as_occupied: bool = False,
) -> GridMap:
    """Build GridMap directly from a ROS 2 nav_msgs/OccupancyGrid payload.

    OccupancyGrid stores row 0 at the bottom (origin_y), whereas GridMap stores
    row 0 at the top of the image; np.flipud aligns the two conventions cleanly.
    """
    if resolution <= 0.0:
        raise ValueError(f"Map resolution must be positive, got {resolution}")
    arr = np.asarray(data, dtype=np.int16).reshape((int(height), int(width)))
    img = np.flipud(arr)

    occupied = img >= int(occupied_thresh)
    unknown = img < 0
    if treat_unknown_as_occupied:
        free = (img >= 0) & (~occupied)
    else:
        free = ~occupied

    traversable, inflation = _inflate_traversable(
        free, float(resolution), robot_radius, safety_margin
    )
    return GridMap(
        occupied=occupied,
        free=free,
        unknown=unknown,
        traversable=traversable,
        resolution=float(resolution),
        origin=(float(origin_x), float(origin_y), 0.0),
        inflation_radius=inflation,
    )


# --------------------------------------------------------------------------- #
def _read_image(path: str) -> np.ndarray:
    """Read the map image as an 8-bit grayscale array. PGM (P5) needs no extra library."""
    with open(path, "rb") as f:
        data = f.read()

    if data[:2] == b"P5":
        tokens, pos = [], 0
        while len(tokens) < 4:                   # magic, width, height, maxval
            while data[pos:pos + 1].isspace():
                pos += 1
            if data[pos:pos + 1] == b"#":        # comment line
                while data[pos:pos + 1] not in (b"\n", b""):
                    pos += 1
                continue
            start = pos
            while not data[pos:pos + 1].isspace():
                pos += 1
            tokens.append(data[start:pos])
        pos += 1                                 # one whitespace after maxval
        width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
        if maxval > 255:
            raise ValueError(f"{path}: only 8-bit PGM maps are supported")
        pixels = np.frombuffer(data, dtype=np.uint8, count=width * height, offset=pos)
        return pixels.reshape(height, width)

    try:                                         # e.g. map.png
        from PIL import Image
    except ImportError as e:
        raise ValueError(f"{path} is not a binary PGM (P5); install Pillow to read "
                         f"other image formats") from e
    return np.array(Image.open(path).convert("L"))


def find_map_yaml(*search_dirs: str) -> list:
    """Find ROS map yaml files (with `image:` and `resolution:`) in priority order."""
    for d in search_dirs:
        found = []
        for f in sorted(glob.glob(os.path.join(d, "*.yaml")) + glob.glob(os.path.join(d, "*.yml"))):
            try:
                with open(f) as fh:
                    text = fh.read()
            except OSError:
                continue
            if "image:" in text and "resolution:" in text:
                found.append(f)
        if found:
            return found
    return []


def load_map(yaml_path: str, robot_radius: float = 0.22,
             safety_margin: float = 0.03) -> GridMap:
    """Load map.yaml (+ image) and build the inflated planning grid."""
    meta = {}
    with open(yaml_path) as f:
        for line in f:
            line = line.split("#")[0].strip()
            if ":" in line:
                key, value = line.split(":", 1)
                meta[key.strip()] = value.strip()

    yaml_dir = os.path.dirname(os.path.abspath(yaml_path))
    image_path = meta["image"].strip("'\"")
    if not os.path.isabs(image_path):
        image_path = os.path.join(yaml_dir, image_path)
    if not os.path.exists(image_path):
        base = os.path.splitext(os.path.abspath(yaml_path))[0]
        for ext in (".pgm", ".png", ".jpg"):
            if os.path.exists(base + ext):
                warnings.warn(f"'{meta['image']}' named in {os.path.basename(yaml_path)} was "
                              f"not found; using {os.path.basename(base + ext)} instead.")
                image_path = base + ext
                break
        else:
            raise FileNotFoundError(f"map image '{meta['image']}' (named in "
                                    f"{os.path.basename(yaml_path)}) not found in {yaml_dir}")

    resolution = float(meta["resolution"])
    origin = tuple(float(v) for v in meta["origin"].strip("[]").split(","))
    negate = int(meta.get("negate", 0))
    occ_thresh = float(meta.get("occupied_thresh", 0.65))
    free_thresh = float(meta.get("free_thresh", 0.196))

    if len(origin) > 2 and abs(origin[2]) > 1e-9:
        warnings.warn("map.yaml origin has a non-zero yaw; the rotation is ignored.")
    if meta.get("mode", "trinary") != "trinary":
        warnings.warn(f"map mode '{meta['mode']}' is treated as 'trinary'.")

    pix = _read_image(image_path).astype(float)
    p = pix / 255.0 if negate else (255.0 - pix) / 255.0
    occupied = p > occ_thresh
    free = p < free_thresh
    unknown = ~occupied & ~free

    traversable, inflation = _inflate_traversable(free, resolution, robot_radius, safety_margin)
    return GridMap(occupied, free, unknown, traversable, resolution, origin, inflation)
