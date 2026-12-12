"""
path_smoother.py - SMOOTH the path (stage 2).

    waypoints (from path_finder.py)  ->  smooth curve of N evenly spaced points

This module knows nothing about A* or about map files. It only needs:
  * the waypoints to smooth                               (required)
  * an optional `is_free(x, y)` function to verify the curve does not touch an
    obstacle                                              (recommended)
  * an optional dense fallback path (the raw A* path), used only if a spline would
    cut into an obstacle

Two methods are available:
  'cubic'   - arc-length cubic spline: x(s), y(s) fitted separately, s = distance
              along the path. Chapter 10 of the Software-in-the-Loop report (Listing 10.5).
  'bspline' - interpolating cubic B-spline through the waypoints (C2 continuous).
              Chapter 7 of the MIL report (Listing 7).
Either way the curve is resampled so the output points are evenly spaced along the
path (what a pure-pursuit controller with an index look-ahead expects).
"""

from __future__ import annotations

import math

import numpy as np
from scipy.interpolate import CubicSpline, splev, splprep


def path_length(pts: np.ndarray) -> float:
    pts = np.asarray(pts, dtype=float)
    return float(np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1])).sum())


def densify(pts: np.ndarray, max_gap: float = 0.4) -> np.ndarray:
    """
    Insert evenly spaced points on every segment longer than `max_gap` metres.
    A spline through a few far-apart waypoints overshoots (bulges) between them;
    with extra points on the straight parts it only rounds the corners.
    """
    pts = np.asarray(pts, dtype=float)
    out = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(1, int(math.ceil(math.hypot(*(b - a)) / max_gap)))
        for k in range(1, n + 1):
            out.append(a + (b - a) * (k / n))
    return np.array(out)


def _drop_duplicates(pts: np.ndarray) -> np.ndarray:
    keep = np.insert(np.hypot(*np.diff(pts, axis=0).T) > 1e-9, 0, True)
    return pts[keep]


def _resample_by_arc_length(curve: np.ndarray, num_points: int) -> np.ndarray:
    s = np.insert(np.cumsum(np.hypot(*np.diff(curve, axis=0).T)), 0, 0.0)
    s_new = np.linspace(0.0, s[-1], num_points)
    return np.column_stack((np.interp(s_new, s, curve[:, 0]), np.interp(s_new, s, curve[:, 1])))


def arc_length_cubic_spline(pts: np.ndarray, num_points: int = 200) -> np.ndarray:
    """Listing 10.5: fit x(s) and y(s) with cubic splines, evaluate at uniform s."""
    pts = _drop_duplicates(np.asarray(pts, dtype=float))
    if len(pts) < 2:
        return pts
    s = np.insert(np.cumsum(np.hypot(*np.diff(pts, axis=0).T)), 0, 0.0)
    s_new = np.linspace(0.0, s[-1], num_points)
    cs_x = CubicSpline(s, pts[:, 0], bc_type="not-a-knot")
    cs_y = CubicSpline(s, pts[:, 1], bc_type="not-a-knot")
    return np.column_stack((cs_x(s_new), cs_y(s_new)))


def cubic_bspline(pts: np.ndarray, num_points: int = 200) -> np.ndarray:
    """Listing 7 (MIL report): interpolating cubic B-spline, resampled by arc length."""
    pts = _drop_duplicates(np.asarray(pts, dtype=float))
    if len(pts) < 2:
        return pts
    k = min(3, len(pts) - 1)                       # degree 3 needs at least 4 points
    tck, _ = splprep([pts[:, 0], pts[:, 1]], k=k, s=0)
    x, y = splev(np.linspace(0.0, 1.0, 20 * num_points), tck)
    return _resample_by_arc_length(np.column_stack((x, y)), num_points)


def headings(path: np.ndarray) -> np.ndarray:
    """Heading angle (rad) at every point, from the path tangent."""
    d = np.gradient(path, axis=0)
    return np.arctan2(d[:, 1], d[:, 0])


class PathSmoother:
    METHODS = {"cubic": arc_length_cubic_spline, "bspline": cubic_bspline}

    def __init__(self, method: str = "cubic", num_points: int = 200, max_gap: float = 0.4):
        """
        method     : 'cubic' (arc-length cubic spline) or 'bspline'
        num_points : number of points in the smoothed path (report uses 200)
        max_gap    : waypoints are densified to at most this spacing (m) before fitting
        """
        if method not in self.METHODS:
            raise ValueError(f"method must be one of {list(self.METHODS)}")
        self.method, self.num_points, self.max_gap = method, num_points, max_gap

    def smooth(self, waypoints_xy, is_free=None, fallback_xy=None):
        """
        Returns (smoothed_xy, note). smoothed_xy has shape (num_points, 2).

        If `is_free` is given, the curve is checked point by point. When a spline would
        touch an obstacle, denser input is tried (every 8th/5th/3rd/1st fallback point);
        only if everything fails is the unsmoothed fallback path returned.
        """
        fit = self.METHODS[self.method]
        wps = np.asarray(waypoints_xy, dtype=float)

        candidates = [("waypoints + intermediate points", densify(wps, self.max_gap)),
                      ("waypoints only", wps)]
        if fallback_xy is not None:
            raw = np.asarray(fallback_xy, dtype=float)
            for step in (8, 5, 3, 1):
                idx = list(range(0, len(raw), step))
                if idx[-1] != len(raw) - 1:
                    idx.append(len(raw) - 1)
                candidates.append((f"every {step}th raw path point", raw[idx]))

        for label, pts in candidates:
            curve = fit(pts, self.num_points)
            if is_free is None or all(is_free(x, y) for x, y in curve):
                return curve, f"{self.method} spline through {label}"

        if fallback_xy is not None:
            return np.asarray(fallback_xy, dtype=float), "spline touched an obstacle - raw path returned"
        raise RuntimeError("Smoothed path touches an obstacle and no fallback path was given.")
