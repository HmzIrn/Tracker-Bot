#!/usr/bin/env python3
"""Stage 1 Navigation Node: Dynamic OccupancyGrid A* + LOS Waypoint Pruning."""

from __future__ import annotations

import math
import threading
import time
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from std_msgs.msg import Bool, String
import tf2_ros

from custom_navigation.astar import AStarPlanner
from custom_navigation.grid_map import GridMap
from custom_navigation.pil_uart_client import (
    PilPlanError,
    PilUartClient,
    occupancy_grid_to_map_files,
)
from custom_navigation.pruner import WaypointPruner, has_line_of_sight
from custom_navigation.ros_utils import (
    lookup_robot_pose,
    make_pose_stamped,
    pose_to_xyyaw,
    transient_local_qos,
)


def compute_standoff_goal(
    grid_map: GridMap,
    robot_xy: Tuple[float, float],
    human_xy: Tuple[float, float],
    standoff_m: float,
    snap_radius_cells: int = 20,
) -> Tuple[float, float]:
    """Compute a collision-free approach point standoff_m in front of human_xy."""
    hx, hy = human_xy
    if standoff_m <= 0.0:
        return hx, hy
    rx, ry = robot_xy
    dx = rx - hx
    dy = ry - hy
    dist = math.hypot(dx, dy)
    if dist <= 1e-3 or dist <= standoff_m + 0.15:
        return hx, hy

    ux, uy = dx / dist, dy / dist
    cx = hx + ux * standoff_m
    cy = hy + uy * standoff_m
    gr, gc = grid_map.world_to_grid(cx, cy)
    if grid_map.is_free(gr, gc):
        return cx, cy

    snapped = grid_map.nearest_free_cell(gr, gc, max_radius_cells=snap_radius_cells)
    if snapped is not None:
        return grid_map.grid_to_world(*snapped)
    return hx, hy


def _min_dist_to_polyline(px: float, py: float, poly: List[Tuple[float, float]]) -> float:
    if not poly:
        return 0.0
    if len(poly) == 1:
        return math.hypot(px - poly[0][0], py - poly[0][1])
    best = math.inf
    for i in range(len(poly) - 1):
        ax, ay = poly[i]
        bx, by = poly[i + 1]
        vx, vy = bx - ax, by - ay
        l2 = vx * vx + vy * vy
        t = 0.0 if l2 <= 1e-9 else max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / l2))
        proj_x = ax + t * vx
        proj_y = ay + t * vy
        best = min(best, math.hypot(px - proj_x, py - proj_y))
    return best


class IAStarPlannerNode(Node):
    """Subscribes to /map, robot pose, and /goal_pose; publishes pruned /planned_path."""

    def __init__(self) -> None:
        super().__init__("planner_node")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("inflation_radius_m", 0.30)
        self.declare_parameter("occupied_thresh", 50)
        self.declare_parameter("treat_unknown_as_occupied", False)
        self.declare_parameter("clearance_weight", 0.25)
        self.declare_parameter("clearance_margin_m", 0.65)
        self.declare_parameter("snap_radius_cells", 20)
        self.declare_parameter("approach_standoff_m", 0.75)
        self.declare_parameter("replan_interval_sec", 2.0)
        self.declare_parameter("replan_deviation_m", 0.45)
        self.declare_parameter("require_localized", True)

        # Processor-in-the-Loop (Raspberry Pi 3 over UART) parameters
        self.declare_parameter("pil_enabled", True)
        self.declare_parameter("uart_port", "/dev/ttyUSB0")
        self.declare_parameter("uart_baud", 115200)
        self.declare_parameter("pil_timeout_sec", 60.0)
        self.declare_parameter("pil_output_dir", "~/pil_output")
        self.declare_parameter("pil_heuristic", "octile")
        self.declare_parameter("pil_smoother", "cubic")
        self.declare_parameter("pil_robot_radius_m", 0.22)
        self.declare_parameter("pil_safety_margin_m", 0.03)
        self.declare_parameter("pil_cache_map", True)
        self.declare_parameter("pil_publish_smoothed", True)
        self.declare_parameter("pil_fallback_to_local", False)
        self.declare_parameter("pil_auto_replan", False)
        self.declare_parameter("pil_goal_dedup_m", 0.35)
        self.declare_parameter("pil_min_replan_sec", 15.0)
        self.declare_parameter("pil_replan_deviation_m", 0.85)

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.inflation_radius_m = float(self.get_parameter("inflation_radius_m").value)
        self.occupied_thresh = int(self.get_parameter("occupied_thresh").value)
        self.treat_unknown = bool(self.get_parameter("treat_unknown_as_occupied").value)
        self.snap_radius = int(self.get_parameter("snap_radius_cells").value)
        self.approach_standoff_m = float(self.get_parameter("approach_standoff_m").value)
        self.replan_interval_sec = float(self.get_parameter("replan_interval_sec").value)
        self.replan_deviation_m = float(self.get_parameter("replan_deviation_m").value)
        self.require_localized = bool(self.get_parameter("require_localized").value)

        self.pil_enabled = bool(self.get_parameter("pil_enabled").value)
        self.pil_heuristic = str(self.get_parameter("pil_heuristic").value)
        self.pil_smoother = str(self.get_parameter("pil_smoother").value)
        self.pil_robot_radius_m = float(self.get_parameter("pil_robot_radius_m").value)
        self.pil_safety_margin_m = float(self.get_parameter("pil_safety_margin_m").value)
        self.pil_publish_smoothed = bool(self.get_parameter("pil_publish_smoothed").value)
        self.pil_fallback_to_local = bool(self.get_parameter("pil_fallback_to_local").value)
        self.pil_auto_replan = bool(self.get_parameter("pil_auto_replan").value)
        self.pil_goal_dedup_m = float(self.get_parameter("pil_goal_dedup_m").value)
        self.pil_min_replan_sec = float(self.get_parameter("pil_min_replan_sec").value)
        self.pil_replan_deviation_m = float(self.get_parameter("pil_replan_deviation_m").value)
        if self.pil_enabled:
            self.inflation_radius_m = self.pil_robot_radius_m + self.pil_safety_margin_m

        self.pil_client: Optional[PilUartClient] = None
        if self.pil_enabled:
            self.pil_client = PilUartClient(
                port=str(self.get_parameter("uart_port").value),
                baud=int(self.get_parameter("uart_baud").value),
                output_dir=str(self.get_parameter("pil_output_dir").value),
                timeout_sec=float(self.get_parameter("pil_timeout_sec").value),
                cache_map=bool(self.get_parameter("pil_cache_map").value),
            )

        self.planner = AStarPlanner(
            clearance_weight=float(self.get_parameter("clearance_weight").value),
            clearance_margin_m=float(self.get_parameter("clearance_margin_m").value),
        )
        self.grid_map: Optional[GridMap] = None
        self._latest_map_files: Optional[Tuple[bytes, bytes]] = None
        self.amcl_pose: Optional[Tuple[float, float, float]] = None
        self.odom_pose: Optional[Tuple[float, float, float]] = None
        self.localization_ready: Optional[bool] = None
        self.pending_goal: Optional[Tuple[float, float]] = None
        self.active_raw_goal: Optional[Tuple[float, float]] = None
        self.last_planned_path: List[Tuple[float, float]] = []

        self._pil_lock = threading.Lock()
        self._pil_busy: bool = False
        self._queued_goal: Optional[Tuple[float, float]] = None
        self._last_pil_plan_mono: float = -1e9

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        latched = transient_local_qos(depth=1)
        self.path_pub = self.create_publisher(Path, "/planned_path", latched)
        self.smooth_pub = self.create_publisher(Path, "/smoothed_path", latched)
        self.status_pub = self.create_publisher(String, "/nav_status", 10)

        self.create_subscription(OccupancyGrid, "/map", self._map_cb, latched)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._amcl_cb, 10)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self._goal_cb, 10)
        self.create_subscription(Point, "/flutter_goal", self._point_goal_cb, 10)
        self.create_subscription(String, "/nav_status", self._nav_status_cb, 10)
        self.create_subscription(Bool, "/localization_ready", self._loc_ready_cb, latched)

        if self.replan_interval_sec > 0.0:
            self.create_timer(self.replan_interval_sec, self._replan_timer_cb)

        mode_str = (
            f"PIL UART ({self.pil_client.port}@{self.pil_client.baud})"
            if self.pil_enabled and self.pil_client is not None
            else "local A*"
        )
        self.get_logger().info(
            f"IAStarPlannerNode ready [mode={mode_str}, standoff={self.approach_standoff_m:.2f}m, "
            f"replan={self.replan_interval_sec:.1f}s]"
        )

    def _publish_status(self, status: str) -> None:
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)

    def _nav_status_cb(self, msg: String) -> None:
        if msg.data == "reached":
            with self._pil_lock:
                if not self._pil_busy:
                    self.active_raw_goal = None
                    self.last_planned_path = []

    def _loc_ready_cb(self, msg: Bool) -> None:
        self.localization_ready = bool(msg.data)
        if self.localization_ready and self.pending_goal is not None and self.grid_map is not None:
            gx, gy = self.pending_goal
            self.pending_goal = None
            self._plan_to(gx, gy)

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self.grid_map = GridMap.from_occupancy_data(
            msg.data,
            width=msg.info.width,
            height=msg.info.height,
            resolution=msg.info.resolution,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
            inflation_radius_m=self.inflation_radius_m,
            occupied_thresh=self.occupied_thresh,
            treat_unknown_as_occupied=self.treat_unknown,
        )
        if self.pil_enabled:
            self._latest_map_files = occupancy_grid_to_map_files(
                msg.data,
                width=msg.info.width,
                height=msg.info.height,
                resolution=msg.info.resolution,
                origin_x=msg.info.origin.position.x,
                origin_y=msg.info.origin.position.y,
                occupied_thresh=self.occupied_thresh,
            )
        if self.pending_goal is not None:
            gx, gy = self.pending_goal
            self.pending_goal = None
            self._plan_to(gx, gy)
        elif self.active_raw_goal is not None and self._path_needs_replan():
            if self.pil_enabled:
                if not self.pil_auto_replan:
                    return
                with self._pil_lock:
                    if self._pil_busy or (time.monotonic() - self._last_pil_plan_mono) < self.pil_min_replan_sec:
                        return
            self.get_logger().info("Map updated and invalidated path; replanning.")
            self._plan_to(*self.active_raw_goal, is_replan=True)

    def _amcl_cb(self, msg: PoseWithCovarianceStamped) -> None:
        self.amcl_pose = pose_to_xyyaw(msg.pose.pose)

    def _odom_cb(self, msg: Odometry) -> None:
        self.odom_pose = pose_to_xyyaw(msg.pose.pose)

    def _current_pose(self) -> Optional[Tuple[float, float, float]]:
        tf_pose = lookup_robot_pose(self.tf_buffer, target_frame=self.map_frame)
        if tf_pose is not None:
            return tf_pose
        if self.amcl_pose is not None:
            return self.amcl_pose
        if self.require_localized:
            return None
        return self.odom_pose

    def _path_needs_replan(self) -> bool:
        if self.grid_map is None or len(self.last_planned_path) < 2:
            return False
        for i in range(len(self.last_planned_path) - 1):
            r0, c0 = self.grid_map.world_to_grid(*self.last_planned_path[i])
            r1, c1 = self.grid_map.world_to_grid(*self.last_planned_path[i + 1])
            if not has_line_of_sight(self.grid_map, r0, c0, r1, c1):
                return True
        return False

    def _replan_timer_cb(self) -> None:
        if self.active_raw_goal is None or self.grid_map is None or not self.last_planned_path:
            return
        if self.pil_enabled:
            if not self.pil_auto_replan:
                return
            with self._pil_lock:
                if self._pil_busy or (time.monotonic() - self._last_pil_plan_mono) < self.pil_min_replan_sec:
                    return
        pose = self._current_pose()
        if pose is None:
            return
        rx, ry, _ = pose
        dev = _min_dist_to_polyline(rx, ry, self.last_planned_path)
        dev_thresh = self.pil_replan_deviation_m if self.pil_enabled else self.replan_deviation_m
        if dev > dev_thresh or self._path_needs_replan():
            self.get_logger().info(f"Dynamic replan triggered (deviation={dev:.2f}m).")
            self._plan_to(*self.active_raw_goal, is_replan=True)

    def _goal_cb(self, msg: PoseStamped) -> None:
        self._plan_to(float(msg.pose.position.x), float(msg.pose.position.y))

    def _point_goal_cb(self, msg: Point) -> None:
        self._plan_to(float(msg.x), float(msg.y))

    def _publish_local_plan(
        self,
        sx: float,
        sy: float,
        gx: float,
        gy: float,
        tx: float,
        ty: float,
    ) -> None:
        self._publish_status("planning")
        raw_path = self.planner.plan_world(
            self.grid_map, (sx, sy), (tx, ty), snap_radius_cells=self.snap_radius
        )
        if not raw_path:
            self.get_logger().error(
                f"A* failed from ({sx:.2f}, {sy:.2f}) to ({tx:.2f}, {ty:.2f})."
            )
            self._publish_status("failed")
            return

        pruned = WaypointPruner.prune_world(self.grid_map, raw_path)
        self.last_planned_path = list(pruned)

        path_msg = Path()
        path_msg.header.frame_id = self.map_frame
        now = self.get_clock().now().to_msg()
        path_msg.header.stamp = now
        face_yaw = math.atan2(gy - pruned[-1][1], gx - pruned[-1][0]) if math.hypot(gx - pruned[-1][0], gy - pruned[-1][1]) > 0.05 else 0.0
        poses = []
        for idx, (wx, wy) in enumerate(pruned):
            yaw = face_yaw if idx == len(pruned) - 1 else 0.0
            poses.append(make_pose_stamped(wx, wy, yaw, self.map_frame, now))
        path_msg.poses = poses
        self.path_pub.publish(path_msg)
        self.get_logger().info(
            f"Planned path ({sx:.2f},{sy:.2f})->({tx:.2f},{ty:.2f}) [human ({gx:.2f},{gy:.2f})]: "
            f"{len(raw_path)} raw -> {len(pruned)} LOS waypoints"
        )

    def _run_pil_job(
        self,
        sx: float,
        sy: float,
        gx: float,
        gy: float,
        tx: float,
        ty: float,
        map_files: Tuple[bytes, bytes],
    ) -> None:
        assert self.pil_client is not None
        try:
            self.get_logger().info(
                f"[PIL] Sending ({sx:.2f},{sy:.2f})->({tx:.2f},{ty:.2f}) [human ({gx:.2f},{gy:.2f})] to Pi 3 over UART..."
            )
            result = self.pil_client.plan_over_uart(
                map_files[0],
                map_files[1],
                (sx, sy),
                (tx, ty),
                robot_radius_m=self.pil_robot_radius_m,
                safety_margin_m=self.pil_safety_margin_m,
                heuristic=self.pil_heuristic,
                smoother=self.pil_smoother,
                snap=True,
            )

            now = self.get_clock().now().to_msg()
            end_x, end_y = result.waypoints_xy[-1]
            face_yaw = (
                math.atan2(gy - end_y, gx - end_x)
                if math.hypot(gx - end_x, gy - end_y) > 0.05
                else 0.0
            )

            planned_msg = Path()
            planned_msg.header.frame_id = self.map_frame
            planned_msg.header.stamp = now
            planned_msg.poses = [
                make_pose_stamped(
                    wx,
                    wy,
                    face_yaw if idx == len(result.waypoints_xy) - 1 else 0.0,
                    self.map_frame,
                    now,
                )
                for idx, (wx, wy) in enumerate(result.waypoints_xy)
            ]
            self.last_planned_path = list(result.waypoints_xy)
            self.path_pub.publish(planned_msg)

            if self.pil_publish_smoothed:
                smooth_msg = Path()
                smooth_msg.header.frame_id = self.map_frame
                smooth_msg.header.stamp = now
                smooth_msg.poses = [
                    make_pose_stamped(
                        px,
                        py,
                        face_yaw if idx == len(result.trajectory_xyyaw) - 1 else yaw,
                        self.map_frame,
                        now,
                    )
                    for idx, (px, py, yaw) in enumerate(result.trajectory_xyyaw)
                ]
                self.smooth_pub.publish(smooth_msg)

            with self._pil_lock:
                self._last_pil_plan_mono = time.monotonic()

            self.get_logger().info(
                f"[PIL] Pi 3 completed in {result.elapsed_sec:.2f}s (map_sent={result.map_sent}): "
                f"{len(result.waypoints_xy)} waypoints, {len(result.trajectory_xyyaw)} trajectory pts "
                f"-> {result.output_dir}"
            )
        except PilPlanError as exc:
            self.get_logger().error(f"[PIL] Pi 3 UART planning failed: {exc}")
            if self.pil_fallback_to_local and self.grid_map is not None:
                self.get_logger().warn("[PIL] Falling back to local laptop A* planner.")
                self._publish_local_plan(sx, sy, gx, gy, tx, ty)
            else:
                self._publish_status("failed")
        except Exception as exc:
            self.get_logger().error(f"[PIL] Unexpected worker error: {exc}")
            self._publish_status("failed")
        finally:
            next_goal = None
            with self._pil_lock:
                self._pil_busy = False
                if self._queued_goal is not None:
                    next_goal = self._queued_goal
                    self._queued_goal = None
            if next_goal is not None and rclpy.ok():
                self.get_logger().info(
                    f"[PIL] Dispatching latest queued goal ({next_goal[0]:.2f}, {next_goal[1]:.2f})."
                )
                self._plan_to(*next_goal)

    def _plan_to(self, gx: float, gy: float, is_replan: bool = False) -> None:
        if self.require_localized and self.localization_ready is False:
            self.pending_goal = (gx, gy)
            self._publish_status("awaiting_localization")
            self.get_logger().warn("Localization not ready (/localization_ready=false); deferring goal.")
            return

        if self.grid_map is None:
            self.pending_goal = (gx, gy)
            self.get_logger().warn("Waiting for /map before planning.")
            return

        pose = self._current_pose()
        if pose is None:
            if self.require_localized:
                self.pending_goal = (gx, gy)
                self._publish_status("awaiting_localization")
                self.get_logger().warn("No localized map pose (/amcl_pose or map->base TF); deferring goal.")
                return
            self.get_logger().warn("No robot pose yet (/amcl_pose, TF, or /odom); assuming (0, 0).")
            sx, sy = 0.0, 0.0
        else:
            sx, sy, _ = pose

        if not self.pil_enabled or self.pil_client is None:
            self.active_raw_goal = (gx, gy)
            tx, ty = compute_standoff_goal(
                self.grid_map,
                (sx, sy),
                (gx, gy),
                standoff_m=self.approach_standoff_m,
                snap_radius_cells=self.snap_radius,
            )
            self._publish_local_plan(sx, sy, gx, gy, tx, ty)
            return

        with self._pil_lock:
            if (
                not is_replan
                and self.active_raw_goal is not None
                and (self._pil_busy or self.last_planned_path)
                and math.hypot(gx - self.active_raw_goal[0], gy - self.active_raw_goal[1]) < self.pil_goal_dedup_m
            ):
                return

            if self._pil_busy:
                if is_replan:
                    return
                self._queued_goal = (gx, gy)
                self.get_logger().info(
                    f"[PIL] Pi 3 busy; coalesced latest goal ({gx:.2f}, {gy:.2f}) into queue."
                )
                return

            map_files = self._latest_map_files
            if map_files is None:
                self.pending_goal = (gx, gy)
                self.get_logger().warn("[PIL] Waiting for serialized /map before contacting Pi 3.")
                return

            self._pil_busy = True
            self.active_raw_goal = (gx, gy)

        tx, ty = compute_standoff_goal(
            self.grid_map,
            (sx, sy),
            (gx, gy),
            standoff_m=self.approach_standoff_m,
            snap_radius_cells=self.snap_radius,
        )
        self._publish_status("planning")
        worker = threading.Thread(
            target=self._run_pil_job,
            args=(sx, sy, gx, gy, tx, ty, map_files),
            daemon=True,
        )
        worker.start()

    def destroy_node(self) -> bool:
        if self.pil_client is not None:
            self.pil_client.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = IAStarPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
