#!/usr/bin/env python3
"""Stage 2 Navigation Node: Arc-Length Cubic/B-Spline Path Smoother."""

from __future__ import annotations

from typing import Optional

import rclpy
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node

from custom_navigation.bspline_smoother import PathSmootherCore
from custom_navigation.grid_map import GridMap
from custom_navigation.ros_utils import make_pose_stamped, transient_local_qos


class PathSmootherNode(Node):
    """Subscribes to /planned_path and publishes C2-smooth /smoothed_path."""

    def __init__(self) -> None:
        super().__init__("smoother_node")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("num_points", 160)
        self.declare_parameter("max_segment_len_m", 0.65)
        self.declare_parameter("corner_offset_m", 0.25)
        self.declare_parameter("inflation_radius_m", 0.26)

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.inflation_radius_m = float(self.get_parameter("inflation_radius_m").value)
        self.smoother = PathSmootherCore(
            num_points=int(self.get_parameter("num_points").value),
            max_segment_len_m=float(self.get_parameter("max_segment_len_m").value),
            corner_offset_m=float(self.get_parameter("corner_offset_m").value),
        )
        self.grid_map: Optional[GridMap] = None

        latched = transient_local_qos(depth=1)
        self.smooth_pub = self.create_publisher(Path, "/smoothed_path", latched)
        self.create_subscription(Path, "/planned_path", self._path_cb, latched)
        self.create_subscription(OccupancyGrid, "/map", self._map_cb, latched)

        self.get_logger().info("PathSmootherNode ready (/planned_path -> /smoothed_path)")

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self.grid_map = GridMap.from_occupancy_data(
            msg.data,
            width=msg.info.width,
            height=msg.info.height,
            resolution=msg.info.resolution,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
            inflation_radius_m=self.inflation_radius_m,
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
        smoothed = self.smoother.smooth(waypoints, grid_map=self.grid_map)

        out = Path()
        frame = msg.header.frame_id or self.map_frame
        now = self.get_clock().now().to_msg()
        out.header.frame_id = frame
        out.header.stamp = now
        out.poses = [make_pose_stamped(x, y, yaw, frame, now) for x, y, yaw in smoothed]
        self.smooth_pub.publish(out)
        self.get_logger().info(f"Published /smoothed_path with {len(smoothed)} samples.")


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
