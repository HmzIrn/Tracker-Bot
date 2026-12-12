"""Adaptive Pure-Pursuit + PID & constrained LTV-MPC path-following controllers."""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

import numpy as np
from scipy.optimize import minimize


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class SmartPathControllerCore:
    """Path tracker supporting adaptive Pure-Pursuit+PID ('hybrid') and constrained unicycle 'mpc'."""

    def __init__(
        self,
        controller_mode: str = "hybrid",
        v_max: float = 0.24,
        v_min: float = 0.06,
        w_max: float = 1.4,
        lookahead_dist: float = 0.45,
        goal_tolerance: float = 0.16,
        slow_down_dist: float = 0.55,
        rotate_in_place_thresh: float = 1.15,
        k_theta: float = 1.8,
        k_damping: float = 0.15,
    ) -> None:
        self.controller_mode = controller_mode
        self.v_max = float(v_max)
        self.v_min = float(v_min)
        self.w_max = float(w_max)
        self.lookahead_dist = float(lookahead_dist)
        self.goal_tolerance = float(goal_tolerance)
        self.slow_down_dist = float(slow_down_dist)
        self.rotate_in_place_thresh = float(rotate_in_place_thresh)
        self.k_theta = float(k_theta)
        self.k_damping = float(k_damping)

        self.path: List[Tuple[float, float, float]] = []
        self.progress_idx: int = 0
        self.prev_heading_err: float = 0.0
        self._aligning: bool = False
        self.prev_u = np.zeros(2, dtype=float)

    def set_path(self, path: List[Tuple[float, float, float]]) -> None:
        self.path = list(path)
        self.progress_idx = 0
        self.prev_heading_err = 0.0
        self._aligning = False
        self.prev_u = np.zeros(2, dtype=float)

    def clear_path(self) -> None:
        self.path = []
        self.progress_idx = 0
        self.prev_heading_err = 0.0
        self._aligning = False
        self.prev_u = np.zeros(2, dtype=float)

    def _update_closest_index(self, x: float, y: float) -> int:
        n = len(self.path)
        window_end = min(n, self.progress_idx + 45)
        best_idx = self.progress_idx
        best_d2 = math.inf
        for i in range(self.progress_idx, window_end):
            px, py, _ = self.path[i]
            d2 = (px - x) ** 2 + (py - y) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_idx = i
        self.progress_idx = best_idx
        return best_idx

    def _find_lookahead_point(
        self, x: float, y: float, start_idx: int, lookahead: float
    ) -> Tuple[float, float, float]:
        for i in range(start_idx, len(self.path)):
            px, py, pyaw = self.path[i]
            if math.hypot(px - x, py - y) >= lookahead:
                return px, py, pyaw
        return self.path[-1]

    def _mpc_step(
        self, x: float, y: float, yaw: float, closest_idx: int
    ) -> Optional[Tuple[float, float]]:
        horizon = 6
        dt = 0.12
        refs = []
        for k in range(1, horizon + 1):
            idx = min(len(self.path) - 1, closest_idx + k * 2)
            refs.append(self.path[idx])
        ref_arr = np.asarray([(r[0], r[1]) for r in refs], dtype=float)

        u0 = np.tile(np.array([max(self.v_min, 0.15), 0.0]), horizon)
        bounds = [(0.0, self.v_max), (-self.w_max, self.w_max)] * horizon

        def cost(u: np.ndarray) -> float:
            sx, sy, st = x, y, yaw
            total = 0.0
            for k in range(horizon):
                vk = u[2 * k]
                wk = u[2 * k + 1]
                sx += vk * math.cos(st) * dt
                sy += vk * math.sin(st) * dt
                st = normalize_angle(st + wk * dt)
                dx = sx - ref_arr[k, 0]
                dy = sy - ref_arr[k, 1]
                total += 12.0 * (dx * dx + dy * dy) + 0.3 * (wk * wk)
                if k > 0:
                    total += 0.25 * ((vk - u[2 * (k - 1)]) ** 2 + (wk - u[2 * (k - 1) + 1]) ** 2)
            return total

        res = minimize(cost, u0, method="SLSQP", bounds=bounds, options={"maxiter": 25, "ftol": 1e-3})
        if not res.success and not np.all(np.isfinite(res.x)):
            return None
        return float(res.x[0]), float(res.x[1])

    def compute_velocity(
        self,
        x: float,
        y: float,
        yaw: float,
        dt: float = 0.05,
        min_front_scan_m: Optional[float] = None,
        emergency_stop_m: float = 0.26,
    ) -> Tuple[float, float, str]:
        """Compute (v, w, status) where status is 'idle' | 'following' | 'reached' | 'blocked'."""
        if not self.path:
            return 0.0, 0.0, "idle"

        gx, gy, _ = self.path[-1]
        dist_to_goal = math.hypot(gx - x, gy - y)
        if dist_to_goal <= self.goal_tolerance:
            self.clear_path()
            return 0.0, 0.0, "reached"

        if min_front_scan_m is not None and min_front_scan_m < emergency_stop_m:
            if dist_to_goal <= max(self.goal_tolerance, 0.40):
                self.clear_path()
                return 0.0, 0.0, "reached"
            # Gentle reverse + turn away from obstacle so robot doesn't deadlock against walls
            return -0.08, 0.75, "blocked"

        closest_idx = self._update_closest_index(x, y)
        lx, ly, _ = self._find_lookahead_point(x, y, closest_idx, self.lookahead_dist)

        angle_to_target = math.atan2(ly - y, lx - x)
        heading_err = normalize_angle(angle_to_target - yaw)
        d_err = normalize_angle(heading_err - self.prev_heading_err) / max(dt, 1e-3)
        self.prev_heading_err = heading_err

        # Rotate in place with wide hysteresis and damped speed so Gazebo inertia
        # never overshoots and ping-pongs back into rotate-in-place mode.
        align_enter = max(self.rotate_in_place_thresh, 0.90)
        align_exit = 0.18
        if abs(heading_err) > align_enter:
            self._aligning = True
        elif abs(heading_err) <= align_exit:
            self._aligning = False

        if self._aligning:
            align_w_cap = min(self.w_max, 0.75)
            w = max(-align_w_cap, min(align_w_cap, 0.9 * heading_err))
            return 0.0, w, "following"

        if self.controller_mode == "mpc":
            mpc_out = self._mpc_step(x, y, yaw, closest_idx)
            if mpc_out is not None:
                v, w = mpc_out
                if dist_to_goal < self.slow_down_dist:
                    v *= max(0.35, dist_to_goal / self.slow_down_dist)
                return float(v), float(w), "following"

        # Hybrid Adaptive Pure-Pursuit + PID Heading Control (MIL Ch. 9-10 optimal choice)
        dx_world = lx - x
        dy_world = ly - y
        local_y = -math.sin(yaw) * dx_world + math.cos(yaw) * dy_world
        ld = max(0.15, math.hypot(dx_world, dy_world))
        curvature = (2.0 * local_y) / (ld * ld)

        # Slow down cleanly on tight turns and near goal
        turn_scale = max(0.30, 1.0 - 0.55 * min(1.0, abs(heading_err) / self.rotate_in_place_thresh))
        goal_scale = min(1.0, dist_to_goal / self.slow_down_dist) if dist_to_goal < self.slow_down_dist else 1.0
        v = max(self.v_min, self.v_max * turn_scale * max(0.35, goal_scale))

        w_pp = v * curvature
        w_pid = self.k_theta * heading_err + self.k_damping * d_err
        w = 0.55 * w_pp + 0.65 * w_pid
        w = max(-self.w_max, min(self.w_max, w))

        return float(v), float(w), "following"
