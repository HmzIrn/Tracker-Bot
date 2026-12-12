#!/usr/bin/env python3
"""Stage 3 Navigation Node: Adaptive Pure-Pursuit + PID / Constrained MPC Controller."""

from __future__ import annotations

import math
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
import tf2_ros

from custom_navigation.controllers import SmartPathControllerCore
from custom_navigation.ros_utils import (
    lookup_robot_pose,
    pose_to_xyyaw,
    transient_local_qos,
)


class SmartPathControllerNode(Node):
    """Follows /smoothed_path using /amcl_pose (with TF + /odom fallback) and /scan shield."""

    def __init__(self) -> None:
        super().__init__("tb3_mpc_controller")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("controller_mode", "hybrid")
        self.declare_parameter("control_rate_hz", 20.0)
        self.declare_parameter("v_max", 0.24)
        self.declare_parameter("v_min", 0.06)
        self.declare_parameter("w_max", 1.4)
        self.declare_parameter("lookahead_dist", 0.45)
        self.declare_parameter("goal_tolerance", 0.16)
        self.declare_parameter("slow_down_dist", 0.55)
        self.declare_parameter("rotate_in_place_thresh", 1.15)
        self.declare_parameter("k_theta", 1.8)
        self.declare_parameter("k_damping", 0.15)
        self.declare_parameter("emergency_stop_m", 0.26)
        self.declare_parameter("use_scan_shield", True)

        self.map_frame = str(self.get_parameter("map_frame").value)
        rate_hz = max(5.0, float(self.get_parameter("control_rate_hz").value))
        self.dt = 1.0 / rate_hz
        self.emergency_stop_m = float(self.get_parameter("emergency_stop_m").value)
        self.use_scan_shield = bool(self.get_parameter("use_scan_shield").value)

        self.core = SmartPathControllerCore(
            controller_mode=str(self.get_parameter("controller_mode").value),
            v_max=float(self.get_parameter("v_max").value),
            v_min=float(self.get_parameter("v_min").value),
            w_max=float(self.get_parameter("w_max").value),
            lookahead_dist=float(self.get_parameter("lookahead_dist").value),
            goal_tolerance=float(self.get_parameter("goal_tolerance").value),
            slow_down_dist=float(self.get_parameter("slow_down_dist").value),
            rotate_in_place_thresh=float(self.get_parameter("rotate_in_place_thresh").value),
            k_theta=float(self.get_parameter("k_theta").value),
            k_damping=float(self.get_parameter("k_damping").value),
        )

        self.amcl_pose: Optional[Tuple[float, float, float]] = None
        self.odom_pose: Optional[Tuple[float, float, float]] = None
        self.min_front_scan_m: Optional[float] = None
        self.last_status: str = "idle"
        self._last_tick_sim_sec: Optional[float] = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        latched = transient_local_qos(depth=1)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.status_pub = self.create_publisher(String, "/nav_status", 10)

        self.create_subscription(Path, "/smoothed_path", self._path_cb, latched)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._amcl_cb, 10)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.create_subscription(LaserScan, "/scan", self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Bool, "/stop_robot", self._stop_cb, 10)

        self.create_timer(self.dt, self._control_tick)
        self.get_logger().info(
            f"SmartPathControllerNode ready (mode={self.core.controller_mode}, rate={rate_hz:.0f}Hz)"
        )

    def _publish_status(self, status: str) -> None:
        if status == self.last_status:
            return
        self.last_status = status
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)

    def _publish_twist(self, v: float, w: float) -> None:
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_pub.publish(cmd)

    def _amcl_cb(self, msg: PoseWithCovarianceStamped) -> None:
        self.amcl_pose = pose_to_xyyaw(msg.pose.pose)

    def _odom_cb(self, msg: Odometry) -> None:
        self.odom_pose = pose_to_xyyaw(msg.pose.pose)

    def _scan_cb(self, msg: LaserScan) -> None:
        if not self.use_scan_shield or not msg.ranges:
            self.min_front_scan_m = None
            return
        n = len(msg.ranges)
        best = math.inf
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r <= msg.range_min or r >= msg.range_max:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            # Normalized [-pi, pi], check +-30 degrees ahead
            a = math.atan2(math.sin(angle), math.cos(angle))
            if abs(a) <= 0.52 and r < best:
                best = r
        self.min_front_scan_m = best if math.isfinite(best) else None

    def _path_cb(self, msg: Path) -> None:
        if not msg.poses:
            self.core.clear_path()
            self._publish_twist(0.0, 0.0)
            self._publish_status("idle")
            return
        pts = [pose_to_xyyaw(p.pose) for p in msg.poses]
        self.core.set_path(pts)
        self._last_tick_sim_sec = None
        self._publish_status("following")
        self.get_logger().info(f"Tracking new /smoothed_path ({len(pts)} points).")

    def _stop_cb(self, msg: Bool) -> None:
        if msg.data:
            self.core.clear_path()
            self._publish_twist(0.0, 0.0)
            self._publish_status("idle")

    def _current_pose(self) -> Optional[Tuple[float, float, float]]:
        tf_pose = lookup_robot_pose(self.tf_buffer, target_frame=self.map_frame)
        if tf_pose is not None:
            return tf_pose
        if self.amcl_pose is not None:
            return self.amcl_pose
        return self.odom_pose if self.map_frame == "odom" else None

    def _control_tick(self) -> None:
        if not self.core.path:
            return

        now_sec = self.get_clock().now().nanoseconds * 1e-9
        tick_dt = self.dt
        if now_sec > 0.0:
            if self._last_tick_sim_sec is not None:
                elapsed = now_sec - self._last_tick_sim_sec
                if elapsed < 0.5 * self.dt:
                    return
                tick_dt = max(self.dt, min(0.25, elapsed))
            self._last_tick_sim_sec = now_sec

        pose = self._current_pose()
        if pose is None:
            self._publish_twist(0.0, 0.0)
            return

        x, y, yaw = pose
        v, w, status = self.core.compute_velocity(
            x,
            y,
            yaw,
            dt=tick_dt,
            min_front_scan_m=self.min_front_scan_m if self.use_scan_shield else None,
            emergency_stop_m=self.emergency_stop_m,
        )
        self._publish_twist(v, w)
        self._publish_status(status)
        if status == "reached":
            self.get_logger().info("Goal reached; robot stopped.")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SmartPathControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            try:
                node._publish_twist(0.0, 0.0)
            except Exception:
                pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
