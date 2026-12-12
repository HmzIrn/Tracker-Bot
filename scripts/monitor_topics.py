#!/usr/bin/env python3
"""Clean single-terminal monitor for surveillance + YOLO + custom_navigation + PIL topics."""

from __future__ import annotations

import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String


class TopicMonitor(Node):
    def __init__(self) -> None:
        super().__init__("tracker_topic_monitor")
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._last = {}

        self.create_subscription(String, "/localization_state", self._loc_state_cb, latched)
        self.create_subscription(Bool, "/localization_ready", self._loc_ready_cb, latched)
        self.create_subscription(String, "/person_activity", self._activity_cb, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self._goal_cb, 10)
        self.create_subscription(Path, "/planned_path", self._planned_cb, latched)
        self.create_subscription(Path, "/smoothed_path", self._smoothed_cb, latched)
        self.create_subscription(String, "/nav_status", self._nav_status_cb, 10)
        print("--- Monitoring localization, YOLO activity/goal, and PIL navigation ---", flush=True)

    def _print_change(self, key: str, msg: str) -> None:
        if self._last.get(key) == msg:
            return
        self._last[key] = msg
        print(msg, flush=True)

    def _loc_state_cb(self, msg: String) -> None:
        self._print_change("loc_state", f"[loc] state = {msg.data}")

    def _loc_ready_cb(self, msg: Bool) -> None:
        self._print_change("loc_ready", f"[loc] ready = {msg.data}")

    def _activity_cb(self, msg: String) -> None:
        self._print_change("activity", f"[yolo] activity = {msg.data}")

    def _goal_cb(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        print(
            f"[goal] /goal_pose -> x={p.x:.2f}, y={p.y:.2f} (frame={msg.header.frame_id})",
            flush=True,
        )

    def _planned_cb(self, msg: Path) -> None:
        if msg.poses:
            s = msg.poses[0].pose.position
            g = msg.poses[-1].pose.position
            print(
                f"[plan] /planned_path: {len(msg.poses)} waypoints "
                f"({s.x:.2f},{s.y:.2f}) -> ({g.x:.2f},{g.y:.2f})",
                flush=True,
            )

    def _smoothed_cb(self, msg: Path) -> None:
        if msg.poses:
            print(f"[smooth] /smoothed_path: {len(msg.poses)} poses", flush=True)

    def _nav_status_cb(self, msg: String) -> None:
        self._print_change("nav_status", f"[nav] status = {msg.data}")


def main() -> int:
    rclpy.init()
    node = TopicMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
