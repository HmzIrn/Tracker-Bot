"""Shared ROS 2 QoS, pose, and quaternion utilities for custom_navigation nodes."""

from __future__ import annotations

import math
from typing import Optional, Tuple

from geometry_msgs.msg import Pose, PoseStamped, Quaternion
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def transient_local_qos(depth: int = 1) -> QoSProfile:
    """QoS matching nav2_map_server (/map) and GUI expectations (/planned_path, /smoothed_path)."""
    return QoSProfile(
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
    )


def yaw_from_quaternion(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float) -> Quaternion:
    q = Quaternion()
    q.w = math.cos(yaw / 2.0)
    q.z = math.sin(yaw / 2.0)
    return q


def make_pose_stamped(x: float, y: float, yaw: float, frame_id: str, stamp) -> PoseStamped:
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    msg.pose.position.z = 0.0
    msg.pose.orientation = quaternion_from_yaw(yaw)
    return msg


def pose_to_xyyaw(pose: Pose) -> Tuple[float, float, float]:
    return (
        float(pose.position.x),
        float(pose.position.y),
        yaw_from_quaternion(pose.orientation),
    )


def lookup_robot_pose(
    tf_buffer,
    target_frame: str = "map",
    source_frames: Tuple[str, ...] = ("base_footprint", "base_link"),
) -> Optional[Tuple[float, float, float]]:
    """Query TF tree for map -> robot base pose, returning (x, y, yaw) or None."""
    if tf_buffer is None:
        return None
    import rclpy.time

    for frame in source_frames:
        try:
            t = tf_buffer.lookup_transform(target_frame, frame, rclpy.time.Time())
            tx = t.transform.translation
            rot = t.transform.rotation
            q = Quaternion(x=rot.x, y=rot.y, z=rot.z, w=rot.w)
            return float(tx.x), float(tx.y), yaw_from_quaternion(q)
        except Exception:
            continue
    return None
