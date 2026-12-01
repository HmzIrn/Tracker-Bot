#!/usr/bin/env python3
"""Stage 2 Navigation Node: Arc-Length Cubic/B-Spline Path Smoother."""

from __future__ import annotations

from typing import Optional

import rclpy
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node

from custom_navigation.map_loader import GridMap, from_occupancy_data
from custom_navigation.path_smoother import PathSmoother, headings
from custom_navigation.ros_utils import make_pose_stamped, transient_local_qos


class PathSmootherNode(Node):
    """Subscribes to /planned_path and publishes C2-smooth /smoothed_path."""

    def __init__(self) -> None:
        super().__init__("smoother_node")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("smoother_method", "cubic")
        self.declare_parameter("num_points", 160)
        self.declare_parameter("max_gap_m", 0.4)
        self.declare_parameter("robot_radius_m", 0.22)
        self.declare_parameter("safety_margin_m", 0.03)
        self.declare_parameter("inflation_radius_m", 0.25)

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.robot_radius_m = float(self.get_parameter("robot_radius_m").value)
        self.safety_margin_m = float(self.get_parameter("safety_margin_m").value)
        inflation_param = float(self.get_parameter("inflation_radius_m").value)
        if self.robot_radius_m + self.safety_margin_m <= 0.0 and inflation_param > 0.0:
            self.robot_radius_m = inflation_param
            self.safety_margin_m = 0.0

        self.smoother = PathSmoother(
            method=str(self.get_parameter("smoother_method").value),
            num_points=int(self.get_parameter("num_points").value),
            max_gap=float(self.get_parameter("max_gap_m").value),
        )
        self.grid_map: Optional[GridMap] = None

        latched = transient_local_qos(depth=1)
        self.smooth_pub = self.create_publisher(Path, "/smoothed_path", latched)
        self.create_subscription(Path, "/planned_path", self._path_cb, latched)
        self.create_subscription(OccupancyGrid, "/map", self._map_cb, latched)

        self.get_logger().info(
            f"PathSmootherNode ready (/planned_path -> /smoothed_path, method={self.smoother.method})"
        )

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
            occupied_thresh=50,
            treat_unknown_as_occupied=False,
        )

    def _path_cb(self, msg: Path) -> None:
        if not msg.poses:
            empty = Path()
            empty.header.frame_id = self.map_frame
            empty.header.stamp = self.get_clock().now().to_msg()
            self.smooth_pub.publish(empty)
            return

        waypoints = [(float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses]
        is_free_fn = self.grid_map.is_free_world if self.grid_map is not None else None
        smoothed_xy, note = self.smoother.smooth(
            waypoints,
            is_free=is_free_fn,
            fallback_xy=waypoints,
        )
        yaws = headings(smoothed_xy)
        if len(smoothed_xy) > 0:
            last_q = msg.poses[-1].pose.orientation
            if abs(last_q.z) > 1e-6 or abs(last_q.w - 1.0) > 1e-6:
                import math
                yaws[-1] = math.atan2(
                    2.0 * (last_q.w * last_q.z + last_q.x * last_q.y),
                    1.0 - 2.0 * (last_q.y * last_q.y + last_q.z * last_q.z),
                )

        out = Path()
        frame = msg.header.frame_id or self.map_frame
        now = self.get_clock().now().to_msg()
        out.header.frame_id = frame
        out.header.stamp = now
        out.poses = [
            make_pose_stamped(float(x), float(y), float(yaw), frame, now)
            for (x, y), yaw in zip(smoothed_xy, yaws)
        ]
        self.smooth_pub.publish(out)
        self.get_logger().info(f"Published /smoothed_path with {len(smoothed_xy)} samples ({note}).")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PathSmootherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
