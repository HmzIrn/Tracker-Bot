#!/usr/bin/env python3
"""Readiness handshake & initial-pose gate for AMCL (and SLAM) localization."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
import tf2_ros

from custom_navigation.map_validator import validate_map_yaml
from custom_navigation.ros_utils import transient_local_qos


@dataclass
class ReadinessSnapshot:
    map_valid: bool = True
    map_error: str = ""
    has_map: bool = False
    has_scan: bool = False
    has_odom: bool = False
    has_odom_tf: bool = False
    has_map_odom_tf: bool = False
    amcl_age_sec: Optional[float] = None


class LocalizationGateCore:
    """Pure state machine for localization readiness & stamped initial-pose triggering."""

    def __init__(self, nav_mode: str = "localize", amcl_freshness_sec: float = 3.0) -> None:
        self.nav_mode = nav_mode
        self.amcl_freshness_sec = float(amcl_freshness_sec)
        self.state: str = "checking_map" if nav_mode == "localize" else "mapping"
        self.error: str = ""
        self.ready: bool = False
        self.initial_pose_sent: bool = False
        self.ever_localized: bool = False
        self.last_seed_mono: float = -1e9

    def evaluate(self, snap: ReadinessSnapshot) -> tuple[str, bool, str, bool]:
        """Return (state, ready, error, should_send_initial_pose)."""
        if self.nav_mode == "slam":
            if not snap.has_scan or not snap.has_odom or not snap.has_odom_tf:
                self.state = "starting_robot"
                self.ready = False
                self.error = "Waiting for /scan, /odom, and odom->base_footprint TF"
                return self.state, self.ready, self.error, False
            if not snap.has_map or not snap.has_map_odom_tf:
                self.state = "mapping"
                self.ready = False
                self.error = "Waiting for SLAM /map and map->odom TF"
                return self.state, self.ready, self.error, False
            self.state = "mapping"
            self.ready = True
            self.error = ""
            return self.state, self.ready, self.error, False

        if not snap.map_valid:
            self.state = "failed"
            self.ready = False
            self.error = snap.map_error or "Invalid map YAML or image"
            return self.state, self.ready, self.error, False

        if not snap.has_scan or not snap.has_odom or not snap.has_odom_tf:
            self.state = "starting_localization"
            self.ready = False
            self.error = "Waiting for /scan, /odom, and odom->base_footprint TF"
            return self.state, self.ready, self.error, False

        if not snap.has_map:
            self.state = "starting_localization"
            self.ready = False
            self.error = "Waiting for map_server /map"
            return self.state, self.ready, self.error, False

        amcl_fresh = snap.amcl_age_sec is not None and snap.amcl_age_sec <= self.amcl_freshness_sec
        if amcl_fresh and snap.has_map_odom_tf:
            self.ever_localized = True
            self.state = "localized"
            self.ready = True
            self.error = ""
            return self.state, self.ready, self.error, False

        # AMCL only publishes /amcl_pose when the robot moves (>= update_min_d / update_min_a).
        # Once localized, keep ready=True while waiting on Pi UART or when stopped at goal.
        if self.ever_localized and snap.has_map_odom_tf:
            self.state = "localized"
            self.ready = True
            self.error = ""
            return self.state, self.ready, self.error, False

        self.state = "awaiting_initial_pose"
        self.ready = False
        if snap.amcl_age_sec is not None and snap.amcl_age_sec > self.amcl_freshness_sec:
            self.error = f"AMCL pose stale ({snap.amcl_age_sec:.1f}s old)"
        else:
            self.error = "Waiting for fresh /amcl_pose and map->odom TF"

        should_seed = (not self.initial_pose_sent) and (not self.ever_localized)
        return self.state, self.ready, self.error, should_seed


class BringupGateNode(Node):
    """Publishes /localization_state, /localization_ready, /localization_error, and /initialpose."""

    def __init__(self) -> None:
        super().__init__("bringup_gate_node")
        self.declare_parameter("nav_mode", "localize")
        self.declare_parameter("map_yaml", "")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("amcl_freshness_sec", 3.0)
        self.declare_parameter("sensor_timeout_sec", 10.0)
        self.declare_parameter("auto_initial_pose", True)
        self.declare_parameter("initial_x", 6.2)
        self.declare_parameter("initial_y", 6.0)
        self.declare_parameter("initial_yaw", 0.0)

        self.nav_mode = str(self.get_parameter("nav_mode").value)
        self.map_yaml = str(self.get_parameter("map_yaml").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.sensor_timeout_sec = float(self.get_parameter("sensor_timeout_sec").value)
        self.auto_initial_pose = bool(self.get_parameter("auto_initial_pose").value)
        self.initial_x = float(self.get_parameter("initial_x").value)
        self.initial_y = float(self.get_parameter("initial_y").value)
        self.initial_yaw = float(self.get_parameter("initial_yaw").value)

        self.core = LocalizationGateCore(
            nav_mode=self.nav_mode,
            amcl_freshness_sec=float(self.get_parameter("amcl_freshness_sec").value),
        )

        self.map_valid = True
        self.map_error = ""
        if self.nav_mode == "localize" and self.map_yaml:
            res = validate_map_yaml(self.map_yaml)
            self.map_valid = res.ok
            self.map_error = res.error
            if not res.ok:
                self.get_logger().error(f"Map validation failed: {res.error}")

        self.has_map = False
        self.last_scan_mono: Optional[float] = None
        self.last_odom_mono: Optional[float] = None
        self.last_amcl_mono: Optional[float] = None
        self._last_published_state = ""
        self._starting_loc_since: Optional[float] = None
        self._last_lifecycle_retry_mono: float = -1e9
        self._lifecycle_mgr_client = None
        if self.nav_mode == "localize":
            try:
                from nav2_msgs.srv import ManageLifecycleNodes
                self._lifecycle_mgr_client = self.create_client(
                    ManageLifecycleNodes,
                    "/lifecycle_manager_localization/manage_lifecycle_nodes",
                )
            except Exception:
                self._lifecycle_mgr_client = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        latched = transient_local_qos(depth=1)
        self.state_pub = self.create_publisher(String, "/localization_state", latched)
        self.ready_pub = self.create_publisher(Bool, "/localization_ready", latched)
        self.error_pub = self.create_publisher(String, "/localization_error", latched)
        self.init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)

        self.create_subscription(OccupancyGrid, "/map", self._map_cb, latched)
        self.create_subscription(LaserScan, "/scan", self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._amcl_cb, 10)

        self.create_timer(0.5, self._tick)
        self.get_logger().info(f"BringupGateNode ready (mode={self.nav_mode})")

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self.has_map = msg.info.width > 0 and msg.info.height > 0

    def _scan_cb(self, _msg: LaserScan) -> None:
        self.last_scan_mono = time.monotonic()

    def _odom_cb(self, _msg: Odometry) -> None:
        self.last_odom_mono = time.monotonic()

    def _amcl_cb(self, _msg: PoseWithCovarianceStamped) -> None:
        self.last_amcl_mono = time.monotonic()

    def _has_tf(self, target: str, source: str) -> bool:
        try:
            return self.tf_buffer.can_transform(target, source, rclpy.time.Time())
        except Exception:
            return False

    def _publish_initial_pose(self) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = self.initial_x
        msg.pose.pose.position.y = self.initial_y
        msg.pose.pose.position.z = 0.0
        half = 0.5 * self.initial_yaw
        msg.pose.pose.orientation.z = math.sin(half)
        msg.pose.pose.orientation.w = math.cos(half)
        cov = [0.0] * 36
        cov[0] = 0.25
        cov[7] = 0.25
        cov[35] = 0.0685
        msg.pose.covariance = cov
        self.init_pose_pub.publish(msg)
        self.core.initial_pose_sent = True
        self.get_logger().info(
            f"Published stamped /initialpose ({self.initial_x:.2f}, {self.initial_y:.2f}, yaw={self.initial_yaw:.2f})"
        )

    def _tick(self) -> None:
        now = time.monotonic()
        snap = ReadinessSnapshot(
            map_valid=self.map_valid,
            map_error=self.map_error,
            has_map=self.has_map,
            has_scan=self.last_scan_mono is not None and (now - self.last_scan_mono) < self.sensor_timeout_sec,
            has_odom=self.last_odom_mono is not None and (now - self.last_odom_mono) < self.sensor_timeout_sec,
            has_odom_tf=self._has_tf(self.odom_frame, self.base_frame),
            has_map_odom_tf=self._has_tf(self.map_frame, self.odom_frame),
            amcl_age_sec=(now - self.last_amcl_mono) if self.last_amcl_mono is not None else None,
        )
        state, ready, error, should_seed = self.core.evaluate(snap)
        if should_seed and self.auto_initial_pose:
            self._publish_initial_pose()

        s_msg = String()
        s_msg.data = state
        self.state_pub.publish(s_msg)

        r_msg = Bool()
        r_msg.data = ready
        self.ready_pub.publish(r_msg)

        e_msg = String()
        e_msg.data = error
        self.error_pub.publish(e_msg)

        if state != self._last_published_state:
            self._last_published_state = state
            self.get_logger().info(f"Localization state -> {state} (ready={ready})")
            self._starting_loc_since = now if state == "starting_localization" else None

        # Retry lifecycle_manager STARTUP if AMCL/map_server hit a startup DDS timeout
        if (
            self.nav_mode == "localize"
            and state == "starting_localization"
            and self._lifecycle_mgr_client is not None
            and self._starting_loc_since is not None
            and (now - self._starting_loc_since) >= 5.0
            and (now - self._last_lifecycle_retry_mono) >= 5.0
        ):
            self._last_lifecycle_retry_mono = now
            if self._lifecycle_mgr_client.service_is_ready():
                try:
                    from nav2_msgs.srv import ManageLifecycleNodes
                    req = ManageLifecycleNodes.Request()
                    req.command = ManageLifecycleNodes.Request.STARTUP
                    self._lifecycle_mgr_client.call_async(req)
                    self.get_logger().warn(
                        "Localization stuck in starting_localization; requested lifecycle_manager STARTUP retry."
                    )
                except Exception:
                    pass

        # Re-seed /initialpose every 3.0s only while awaiting first AMCL activation
        if (
            self.auto_initial_pose
            and not self.core.ever_localized
            and state == "awaiting_initial_pose"
            and not should_seed
            and (now - self.core.last_seed_mono) >= 3.0
        ):
            self._publish_initial_pose()
            self.core.last_seed_mono = now
        elif should_seed and self.auto_initial_pose:
            self.core.last_seed_mono = now


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BringupGateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
