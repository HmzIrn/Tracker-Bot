#!/usr/bin/env python3
"""Stage 1 Navigation Node: Dynamic OccupancyGrid A* + LOS Waypoint Pruning."""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from std_msgs.msg import Bool, String
import tf2_ros

from custom_navigation.map_loader import GridMap, from_occupancy_data
from custom_navigation.path_finder import PathFinder, PlanningError
from custom_navigation.ros_utils import (
    lookup_robot_pose,
    make_pose_stamped,
    pose_to_xyyaw,
    transient_local_qos,
)


def compute_standoff_goal(
    grid_map,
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

    if hasattr(grid_map, "world_to_cell"):
        gr, gc = grid_map.world_to_cell(cx, cy)
        if grid_map.is_free_cell(gr, gc):
            return cx, cy
        snapped = grid_map.nearest_traversable(gr, gc)
        if snapped is not None and math.hypot(snapped[0] - gr, snapped[1] - gc) <= snap_radius_cells:
            return grid_map.cell_to_world(*snapped)
        return hx, hy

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
        self.declare_parameter("robot_radius_m", 0.22)
        self.declare_parameter("safety_margin_m", 0.03)
        self.declare_parameter("inflation_radius_m", 0.25)
        self.declare_parameter("occupied_thresh", 50)
        self.declare_parameter("treat_unknown_as_occupied", False)
        self.declare_parameter("heuristic", "octile")
        self.declare_parameter("prune_margin", 0)
        self.declare_parameter("snap_to_free", True)
        self.declare_parameter("snap_radius_cells", 20)
        self.declare_parameter("approach_standoff_m", 0.75)
        self.declare_parameter("replan_interval_sec", 2.0)
        self.declare_parameter("replan_deviation_m", 0.45)
        self.declare_parameter("require_localized", True)

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.robot_radius_m = float(self.get_parameter("robot_radius_m").value)
        self.safety_margin_m = float(self.get_parameter("safety_margin_m").value)
        inflation_param = float(self.get_parameter("inflation_radius_m").value)
        if self.robot_radius_m + self.safety_margin_m <= 0.0 and inflation_param > 0.0:
            self.robot_radius_m = inflation_param
            self.safety_margin_m = 0.0
        self.occupied_thresh = int(self.get_parameter("occupied_thresh").value)
        self.treat_unknown = bool(self.get_parameter("treat_unknown_as_occupied").value)
        self.heuristic = str(self.get_parameter("heuristic").value)
        self.prune_margin = int(self.get_parameter("prune_margin").value)
        self.snap_to_free = bool(self.get_parameter("snap_to_free").value)
        self.snap_radius = int(self.get_parameter("snap_radius_cells").value)
        self.approach_standoff_m = float(self.get_parameter("approach_standoff_m").value)
        self.replan_interval_sec = float(self.get_parameter("replan_interval_sec").value)
        self.replan_deviation_m = float(self.get_parameter("replan_deviation_m").value)
        self.require_localized = bool(self.get_parameter("require_localized").value)

        self.grid_map: Optional[GridMap] = None
        self.path_finder: Optional[PathFinder] = None
        self.amcl_pose: Optional[Tuple[float, float, float]] = None
        self.odom_pose: Optional[Tuple[float, float, float]] = None
        self.localization_ready: Optional[bool] = None
        self.pending_goal: Optional[Tuple[float, float]] = None
        self.active_raw_goal: Optional[Tuple[float, float]] = None
        self.last_planned_path: List[Tuple[float, float]] = []

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        latched = transient_local_qos(depth=1)
        self.path_pub = self.create_publisher(Path, "/planned_path", latched)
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

        self.get_logger().info(
            f"IAStarPlannerNode ready (heuristic={self.heuristic}, "
            f"standoff={self.approach_standoff_m:.2f}m, replan={self.replan_interval_sec:.1f}s)"
        )

    def _publish_status(self, status: str) -> None:
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)

    def _nav_status_cb(self, msg: String) -> None:
        if msg.data == "reached":
            self.active_raw_goal = None
            self.last_planned_path = []

    def _loc_ready_cb(self, msg: Bool) -> None:
        self.localization_ready = bool(msg.data)
        if self.localization_ready and self.pending_goal is not None and self.grid_map is not None:
            gx, gy = self.pending_goal
            self.pending_goal = None
            self._plan_to(gx, gy)

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self.grid_map = from_occupancy_data(
            msg.data,
            width=msg.info.width,
            height=msg.info.height,
            resolution=msg.info.resolution,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
            robot_radius=self.robot_radius_m,
            safety_margin=self.safety_margin_m,
            occupied_thresh=self.occupied_thresh,
            treat_unknown_as_occupied=self.treat_unknown,
        )
        self.path_finder = PathFinder(
            self.grid_map,
            heuristic=self.heuristic,
            prune_margin=self.prune_margin,
        )
        if self.pending_goal is not None:
            gx, gy = self.pending_goal
            self.pending_goal = None
            self._plan_to(gx, gy)
        elif self.active_raw_goal is not None and self._path_needs_replan():
            self.get_logger().info("Map updated and invalidated path; replanning.")
            self._plan_to(*self.active_raw_goal)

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
        if self.path_finder is None or len(self.last_planned_path) < 2:
            return False
        for i in range(len(self.last_planned_path) - 1):
            if not self.path_finder.has_line_of_sight_world(
                self.last_planned_path[i], self.last_planned_path[i + 1]
            ):
                return True
        return False

    def _replan_timer_cb(self) -> None:
        if self.active_raw_goal is None or self.grid_map is None or not self.last_planned_path:
            return
        pose = self._current_pose()
        if pose is None:
            return
        rx, ry, _ = pose
        dev = _min_dist_to_polyline(rx, ry, self.last_planned_path)
        if dev > self.replan_deviation_m or self._path_needs_replan():
            self.get_logger().info(f"Dynamic replan triggered (deviation={dev:.2f}m).")
            self._plan_to(*self.active_raw_goal)

    def _goal_cb(self, msg: PoseStamped) -> None:
        self._plan_to(float(msg.pose.position.x), float(msg.pose.position.y))

    def _point_goal_cb(self, msg: Point) -> None:
        self._plan_to(float(msg.x), float(msg.y))

    def _plan_to(self, gx: float, gy: float) -> None:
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

        self.active_raw_goal = (gx, gy)
        tx, ty = compute_standoff_goal(
            self.grid_map,
            (sx, sy),
            (gx, gy),
            standoff_m=self.approach_standoff_m,
            snap_radius_cells=self.snap_radius,
        )

        self._publish_status("planning")
        if self.path_finder is None:
            self.path_finder = PathFinder(
                self.grid_map,
                heuristic=self.heuristic,
                prune_margin=self.prune_margin,
            )

        try:
            found = self.path_finder.find_path((sx, sy), (tx, ty), snap=self.snap_to_free)
        except PlanningError as exc:
            self.get_logger().error(
                f"A* failed from ({sx:.2f}, {sy:.2f}) to ({tx:.2f}, {ty:.2f}): {exc}"
            )
            self._publish_status("failed")
            return

        pruned = [(float(x), float(y)) for x, y in found.waypoints_xy]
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
            f"{found.nodes_expanded} nodes in {found.search_time * 1000:.1f} ms, "
            f"{len(found.raw_xy)} raw -> {len(pruned)} LOS waypoints"
        )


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
