"""
path_smoother.py - SMOOTH the path (stage 2).

    waypoints (from path_finder.py)  ->  smooth curve of N evenly spaced points

Integrated from path_planning/path_smoother.py into ROS 2 custom_navigation.
"""

from __future__ import annotations

import math

import numpy as np
from scipy.interpolate import CubicSpline, splev, splprep


def path_length(pts: np.ndarray) -> float:
    pts = np.asarray(pts, dtype=float)
    if len(pts) < 2:
        return 0.0
    return float(np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1])).sum())


def densify(pts: np.ndarray, max_gap: float = 0.4) -> np.ndarray:
    """Insert evenly spaced points on every segment longer than `max_gap` metres."""
    pts = np.asarray(pts, dtype=float)
    if len(pts) < 2:
        return pts
    out = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(1, int(math.ceil(math.hypot(*(b - a)) / max_gap)))
        for k in range(1, n + 1):
            out.append(a + (b - a) * (k / n))
    return np.array(out)


def _drop_duplicates(pts: np.ndarray) -> np.ndarray:
    if len(pts) < 2:
        return pts
    keep = np.insert(np.hypot(*np.diff(pts, axis=0).T) > 1e-9, 0, True)
    return pts[keep]


def _resample_by_arc_length(curve: np.ndarray, num_points: int) -> np.ndarray:
    s = np.insert(np.cumsum(np.hypot(*np.diff(curve, axis=0).T)), 0, 0.0)
    if s[-1] < 1e-9:
        return np.repeat(curve[:1], num_points, axis=0)
    s_new = np.linspace(0.0, s[-1], num_points)
    return np.column_stack((np.interp(s_new, s, curve[:, 0]), np.interp(s_new, s, curve[:, 1])))


def arc_length_cubic_spline(pts: np.ndarray, num_points: int = 200) -> np.ndarray:
    """Fit x(s) and y(s) with arc-length cubic splines, evaluate at uniform s."""
    pts = _drop_duplicates(np.asarray(pts, dtype=float))
    if len(pts) < 2:
        return pts
    if len(pts) == 2:
        return _resample_by_arc_length(pts, num_points)
    s = np.insert(np.cumsum(np.hypot(*np.diff(pts, axis=0).T)), 0, 0.0)
    s_new = np.linspace(0.0, s[-1], num_points)
    cs_x = CubicSpline(s, pts[:, 0], bc_type="not-a-knot")
    cs_y = CubicSpline(s, pts[:, 1], bc_type="not-a-knot")
    return np.column_stack((cs_x(s_new), cs_y(s_new)))


def cubic_bspline(pts: np.ndarray, num_points: int = 200) -> np.ndarray:
    """Interpolating cubic B-spline, resampled by arc length."""
    pts = _drop_duplicates(np.asarray(pts, dtype=float))
    if len(pts) < 2:
        return pts
    if len(pts) == 2:
        return _resample_by_arc_length(pts, num_points)
    k = min(3, len(pts) - 1)
    tck, _ = splprep([pts[:, 0], pts[:, 1]], k=k, s=0)
    x, y = splev(np.linspace(0.0, 1.0, 20 * num_points), tck)
    return _resample_by_arc_length(np.column_stack((x, y)), num_points)


def headings(path: np.ndarray) -> np.ndarray:
    """Heading angle (rad) at every point, from the path tangent."""
    path = np.asarray(path, dtype=float)
    if len(path) < 2:
        return np.zeros(len(path), dtype=float)
    d = np.gradient(path, axis=0)
    return np.arctan2(d[:, 1], d[:, 0])


class PathSmoother:
    """Stage-2 smoother supporting arc-length cubic spline and cubic B-spline."""

    METHODS = {"cubic": arc_length_cubic_spline, "bspline": cubic_bspline}

    def __init__(self, method: str = "cubic", num_points: int = 200, max_gap: float = 0.4):
        if method not in self.METHODS:
            raise ValueError(f"method must be one of {list(self.METHODS)}")
        self.method, self.num_points, self.max_gap = method, int(num_points), float(max_gap)

    def smooth(self, waypoints_xy, is_free=None, fallback_xy=None):
        """Return (smoothed_xy, note) with collision-free spline verification."""
        fit = self.METHODS[self.method]
        wps = _drop_duplicates(np.asarray(waypoints_xy, dtype=float))
        if len(wps) < 2:
            return wps, "single point path"

        candidates = [("waypoints + intermediate points", densify(wps, self.max_gap)),
                      ("waypoints only", wps)]
        if fallback_xy is not None:
            raw = _drop_duplicates(np.asarray(fallback_xy, dtype=float))
            if len(raw) >= 2:
                for step in (8, 5, 3, 1):
                    idx = list(range(0, len(raw), step))
                    if idx[-1] != len(raw) - 1:
                        idx.append(len(raw) - 1)
                    candidates.append((f"every {step}th raw path point", raw[idx]))

        for label, pts in candidates:
            curve = fit(pts, self.num_points)
            if is_free is None or all(is_free(float(x), float(y)) for x, y in curve):
                return curve, f"{self.method} spline through {label}"

        if fallback_xy is not None:
            fb = _resample_by_arc_length(np.asarray(fallback_xy, dtype=float), self.num_points)
            return fb, "spline touched an obstacle - linear fallback returned"
        raise RuntimeError("Smoothed path touches an obstacle and no fallback path was given.")
