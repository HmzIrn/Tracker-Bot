#!/usr/bin/env python3
"""Frontier detection and autonomous SLAM exploration controller."""

from __future__ import annotations

import math
import subprocess
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Set, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from std_msgs.msg import Bool, String
import tf2_ros

from custom_navigation.grid_map import GridMap
from custom_navigation.map_validator import validate_map_yaml
from custom_navigation.ros_utils import lookup_robot_pose, make_pose_stamped, transient_local_qos


@dataclass(frozen=True)
class FrontierCandidate:
    wx: float
    wy: float
    size: int
    score: float


def find_frontier_candidates(
    occ: np.ndarray,
    grid_map: GridMap,
    robot_xy: Tuple[float, float],
    min_cluster_size: int = 5,
    blacklist: Optional[Set[Tuple[int, int]]] = None,
    blacklist_radius_cells: int = 6,
) -> List[FrontierCandidate]:
    """Detect free cells adjacent to unknown (-1), cluster them, and return safe reachable targets."""
    h, w = occ.shape
    free_mask = occ == 0
    unknown_mask = occ == -1

    # 4-connected adjacency to unknown
    adj_unknown = np.zeros_like(free_mask, dtype=bool)
    adj_unknown[1:, :] |= unknown_mask[:-1, :]
    adj_unknown[:-1, :] |= unknown_mask[1:, :]
    adj_unknown[:, 1:] |= unknown_mask[:, :-1]
    adj_unknown[:, :-1] |= unknown_mask[:, 1:]

    frontier_mask = free_mask & adj_unknown
    visited = np.zeros_like(frontier_mask, dtype=bool)
    bl = blacklist or set()

    rx, ry = robot_xy
    candidates: List[FrontierCandidate] = []

    fr_rows, fr_cols = np.where(frontier_mask)
    for sr, sc in zip(fr_rows.tolist(), fr_cols.tolist()):
        if visited[sr, sc]:
            continue
        cluster: List[Tuple[int, int]] = []
        q = deque([(sr, sc)])
        visited[sr, sc] = True
        while q:
            r, c = q.popleft()
            cluster.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    if dr == 0 and dc == 0:
                        continue
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < h and 0 <= nc < w and not visited[nr, nc] and frontier_mask[nr, nc]:
                        visited[nr, nc] = True
                        q.append((nr, nc))

        if len(cluster) < min_cluster_size:
            continue

        mean_r = sum(p[0] for p in cluster) / len(cluster)
        mean_c = sum(p[1] for p in cluster) / len(cluster)
        # Pick medoid cell on the frontier cluster so ring-shaped frontiers don't collapse to robot center
        med_r, med_c = min(cluster, key=lambda p: (p[0] - mean_r) ** 2 + (p[1] - mean_c) ** 2)

        # Snap medoid to a safe inflated-free cell
        target_rc: Optional[Tuple[int, int]] = None
        if grid_map.is_free(med_r, med_c):
            target_rc = (med_r, med_c)
        else:
            target_rc = grid_map.nearest_free_cell(med_r, med_c, max_radius_cells=15)
        if target_rc is None:
            continue

        tr, tc = target_rc
        if any(abs(tr - br) <= blacklist_radius_cells and abs(tc - bc) <= blacklist_radius_cells for br, bc in bl):
            continue

        wx, wy = grid_map.grid_to_world(tr, tc)
        dist = math.hypot(wx - rx, wy - ry)
        if dist < 0.35:
            continue

        # Favor larger frontiers that are reasonably close
        score = len(cluster) / (1.0 + 0.6 * dist)
        candidates.append(FrontierCandidate(wx=wx, wy=wy, size=len(cluster), score=score))

    candidates.sort(key=lambda c: c.score, reverse=True)
    return candidates


class FrontierExplorerNode(Node):
    """Autonomous frontier explorer for SLAM mode (single /goal_pose -> custom_navigation)."""

    def __init__(self) -> None:
        super().__init__("frontier_explorer_node")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("inflation_radius_m", 0.50)
        self.declare_parameter("min_frontier_cells", 12)
        self.declare_parameter("goal_timeout_sec", 14.0)
        self.declare_parameter("auto_start", True)
        self.declare_parameter("save_on_complete", True)
        self.declare_parameter("output_map_prefix", "~/maps/auto_map")

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.inflation_radius_m = float(self.get_parameter("inflation_radius_m").value)
        self.min_frontier_cells = int(self.get_parameter("min_frontier_cells").value)
        self.goal_timeout_sec = float(self.get_parameter("goal_timeout_sec").value)
        self.save_on_complete = bool(self.get_parameter("save_on_complete").value)
        self.output_map_prefix = str(Path(str(self.get_parameter("output_map_prefix").value)).expanduser())

        self.state = "exploring" if bool(self.get_parameter("auto_start").value) else "idle"
        self.occ: Optional[np.ndarray] = None
        self.grid_map: Optional[GridMap] = None
        self.active_goal: Optional[Tuple[float, float]] = None
        self.goal_sent_mono: float = 0.0
        self.blacklist: Set[Tuple[int, int]] = set()
        self.saved_ok: bool = False

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        latched = transient_local_qos(depth=1)
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.stop_pub = self.create_publisher(Bool, "/stop_robot", 10)
        self.status_pub = self.create_publisher(String, "/exploration_status", latched)

        self.create_subscription(OccupancyGrid, "/map", self._map_cb, latched)
        self.create_subscription(String, "/nav_status", self._nav_status_cb, 10)
        self.create_subscription(String, "/exploration_cmd", self._cmd_cb, 10)

        self.create_timer(0.75, self._tick)
        self._publish_status(self.state)
        self.get_logger().info(
            f"FrontierExplorerNode ready (state={self.state}, output={self.output_map_prefix})"
        )

    def _publish_status(self, status: str) -> None:
        self.state = status
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)

    def _stop_motion(self) -> None:
        self.active_goal = None
        msg = Bool()
        msg.data = True
        self.stop_pub.publish(msg)

    def _map_cb(self, msg: OccupancyGrid) -> None:
        w, h = msg.info.width, msg.info.height
        if w <= 0 or h <= 0:
            return
        self.occ = np.asarray(msg.data, dtype=np.int16).reshape((h, w))
        self.grid_map = GridMap.from_occupancy_data(
            msg.data,
            width=w,
            height=h,
            resolution=msg.info.resolution,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
            inflation_radius_m=self.inflation_radius_m,
            occupied_thresh=50,
            treat_unknown_as_occupied=False,
        )

    def _nav_status_cb(self, msg: String) -> None:
        if self.state != "exploring" or self.active_goal is None:
            return
        if msg.data == "reached":
            self.get_logger().info("Reached frontier goal; selecting next frontier.")
            self.active_goal = None
        elif msg.data in ("failed", "blocked"):
            self.get_logger().warn(f"Frontier goal {msg.data}; blacklisting and retrying.")
            self._blacklist_active_goal()
            self.active_goal = None

    def _cmd_cb(self, msg: String) -> None:
        cmd = msg.data.strip().lower()
        if cmd in ("start", "resume"):
            self._publish_status("exploring")
        elif cmd == "pause":
            self._stop_motion()
            self._publish_status("paused")
        elif cmd == "stop":
            self._stop_motion()
            self._publish_status("stopped")
        elif cmd == "save":
            self._stop_motion()
            self._save_map()

    def _blacklist_active_goal(self) -> None:
        if self.active_goal is None or self.grid_map is None:
            return
        rc = self.grid_map.world_to_grid(*self.active_goal)
        self.blacklist.add(rc)

    def _save_map(self) -> bool:
        self._publish_status("saving_map")
        out_prefix = Path(self.output_map_prefix)
        out_prefix.parent.mkdir(parents=True, exist_ok=True)
        try:
            proc = subprocess.run(
                [
                    "ros2",
                    "run",
                    "nav2_map_server",
                    "map_saver_cli",
                    "-f",
                    str(out_prefix),
                    "--ros-args",
                    "-p",
                    "save_map_timeout:=10.0",
                    "-p",
                    "map_subscribe_transient_local:=true",
                ],
                capture_output=True,
                text=True,
                timeout=15.0,
                check=False,
            )
            yaml_path = Path(f"{out_prefix}.yaml")
            res = validate_map_yaml(yaml_path)
            if proc.returncode == 0 and res.ok:
                self.saved_ok = True
                self._publish_status("completed")
                self.get_logger().info(f"Saved and validated new map at {yaml_path}")
                return True
            self.get_logger().error(f"Map save/validation failed: rc={proc.returncode} err={res.error or proc.stderr}")
            self._publish_status("failed")
            return False
        except Exception as exc:
            self.get_logger().error(f"Map saver exception: {exc}")
            self._publish_status("failed")
            return False

    def _tick(self) -> None:
        if self.state != "exploring" or self.occ is None or self.grid_map is None:
            return

        pose = lookup_robot_pose(self.tf_buffer, target_frame=self.map_frame)
        if pose is None:
            return

        if self.active_goal is not None:
            if (time.monotonic() - self.goal_sent_mono) > self.goal_timeout_sec:
                self.get_logger().warn("Frontier goal timed out; blacklisting.")
                self._blacklist_active_goal()
                self.active_goal = None
            else:
                return

        rx, ry, _ = pose
        candidates = find_frontier_candidates(
            self.occ,
            self.grid_map,
            (rx, ry),
            min_cluster_size=self.min_frontier_cells,
            blacklist=self.blacklist,
        )
        if not candidates:
            self._stop_motion()
            self.get_logger().info("All reachable frontiers exhausted.")
            if self.save_on_complete:
                self._save_map()
            else:
                self._publish_status("completed")
            return

        best = candidates[0]
        self.active_goal = (best.wx, best.wy)
        self.goal_sent_mono = time.monotonic()
        now = self.get_clock().now().to_msg()
        self.goal_pub.publish(make_pose_stamped(best.wx, best.wy, 0.0, self.map_frame, now))
        self.get_logger().info(
            f"Exploring frontier ({best.wx:.2f}, {best.wy:.2f}) [cells={best.size}, candidates={len(candidates)}]"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontierExplorerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_motion()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
