#!/usr/bin/env python3
"""Mode orchestrator & safe SLAM-to-AMCL handover manager."""

from __future__ import annotations

import os
import signal
import subprocess
import time
from pathlib import Path
from typing import Optional, Tuple

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Bool, String
import tf2_ros

from custom_navigation.map_validator import validate_map_yaml
from custom_navigation.ros_utils import lookup_robot_pose, transient_local_qos


def choose_initial_mode(
    mapping_mode: str,
    existing_map_yaml: str,
    auto_explore_first_run: bool = True,
) -> Tuple[str, str]:
    """Decide ('localize' | 'slam' | 'failed', error_reason) from mode and map validity."""
    mode = mapping_mode.strip().lower()
    if mode == "create_map":
        return "slam", ""

    res = validate_map_yaml(existing_map_yaml)
    if mode == "localize_existing":
        return ("localize", "") if res.ok else ("failed", res.error)

    # 'auto' policy: localize when valid map exists, otherwise map if auto_explore enabled
    if res.ok:
        return "localize", ""
    if auto_explore_first_run:
        return "slam", ""
    return "failed", f"No valid map found and auto_explore_first_run is false: {res.error}"


def _terminate_proc(proc: Optional[subprocess.Popen]) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=6.0)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            proc.wait(timeout=2.0)
        except Exception:
            pass


class AutoMapOrchestratorNode(Node):
    """Manages localize_existing vs create_map vs auto, plus safe SLAM->AMCL handover."""

    def __init__(self) -> None:
        super().__init__("auto_map_manager")
        self.declare_parameter("mapping_mode", "auto")
        self.declare_parameter("existing_map_yaml", "~/maps/sim_world.yaml")
        self.declare_parameter("output_map_prefix", "~/maps/auto_map")
        self.declare_parameter("auto_explore_first_run", True)
        self.declare_parameter("controller_mode", "hybrid")
        self.declare_parameter("initial_x", 6.2)
        self.declare_parameter("initial_y", 6.0)
        self.declare_parameter("initial_yaw", 0.0)

        self.mapping_mode = str(self.get_parameter("mapping_mode").value)
        self.existing_map_yaml = str(Path(str(self.get_parameter("existing_map_yaml").value)).expanduser())
        self.output_map_prefix = str(Path(str(self.get_parameter("output_map_prefix").value)).expanduser())
        self.auto_explore_first_run = bool(self.get_parameter("auto_explore_first_run").value)
        self.controller_mode = str(self.get_parameter("controller_mode").value)
        self.initial_x = float(self.get_parameter("initial_x").value)
        self.initial_y = float(self.get_parameter("initial_y").value)
        self.initial_yaw = float(self.get_parameter("initial_yaw").value)

        self.slam_proc: Optional[subprocess.Popen] = None
        self.nav_proc: Optional[subprocess.Popen] = None
        self.loc_proc: Optional[subprocess.Popen] = None
        self.active_mode: str = "stopped"
        self.exploration_status: str = "idle"
        self.localization_ready: bool = False
        self.handover_in_progress: bool = False
        self.handover_requested: bool = False

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        latched = transient_local_qos(depth=1)
        self.state_pub = self.create_publisher(String, "/orchestrator_state", latched)
        self.stop_pub = self.create_publisher(Bool, "/stop_robot", 10)
        self.exp_cmd_pub = self.create_publisher(String, "/exploration_cmd", 10)

        self.create_subscription(String, "/exploration_status", self._exp_status_cb, latched)
        self.create_subscription(Bool, "/localization_ready", self._loc_ready_cb, latched)
        self.create_subscription(String, "/orchestrator_cmd", self._cmd_cb, 10)

        self._publish_state("checking_map")
        mode, err = choose_initial_mode(
            self.mapping_mode, self.existing_map_yaml, self.auto_explore_first_run
        )
        if mode == "localize":
            self._start_localize(self.existing_map_yaml, self.initial_x, self.initial_y, self.initial_yaw)
        elif mode == "slam":
            self._start_slam()
        else:
            self.get_logger().error(f"Orchestrator failed: {err}")
            self._publish_state("failed")

        self.create_timer(1.0, self._tick)

    def _publish_state(self, state: str) -> None:
        self.active_mode = state
        msg = String()
        msg.data = state
        self.state_pub.publish(msg)
        self.get_logger().info(f"Orchestrator state -> {state}")

    def _exp_status_cb(self, msg: String) -> None:
        self.exploration_status = msg.data

    def _loc_ready_cb(self, msg: Bool) -> None:
        self.localization_ready = bool(msg.data)
        if self.localization_ready and self.active_mode == "starting_localization":
            self._publish_state("localized")

    def _cmd_cb(self, msg: String) -> None:
        cmd = msg.data.strip().lower()
        if cmd == "stop":
            self.stop_all()
        elif cmd == "remap":
            self.stop_all()
            self._start_slam()
        elif cmd == "save_and_switch" and self.active_mode == "mapping":
            self.handover_requested = True
            s = String()
            s.data = "save"
            self.exp_cmd_pub.publish(s)

    def _spawn_ros(self, args: list[str], log_path: Optional[str] = None) -> subprocess.Popen:
        out = open(log_path, "w") if log_path else subprocess.DEVNULL
        return subprocess.Popen(
            args,
            start_new_session=True,
            stdout=out,
            stderr=subprocess.STDOUT,
        )

    def _start_slam(self) -> None:
        self.stop_all()
        self._publish_state("mapping")
        sim_share = get_package_share_directory("surveillance_sim")
        slam_params = os.path.join(sim_share, "config", "slam_params.yaml")
        self.slam_proc = self._spawn_ros([
            "ros2", "launch", "slam_toolbox", "online_async_launch.py",
            "use_sim_time:=true",
            f"slam_params_file:={slam_params}",
            "autostart:=true",
        ])
        self.nav_proc = self._spawn_ros([
            "ros2", "launch", "custom_navigation", "custom_nav.launch.py",
            "use_sim_time:=true",
            f"controller_mode:={self.controller_mode}",
            "nav_mode:=slam",
            "explore:=true",
            "approach_standoff_m:=0.0",
            f"output_map_prefix:={self.output_map_prefix}",
        ])

    def _start_localize(self, map_yaml: str, ix: float, iy: float, iyaw: float) -> None:
        self.stop_all()
        self.localization_ready = False
        self._publish_state("starting_localization")
        sim_share = get_package_share_directory("surveillance_sim")
        amcl_params = os.path.join(sim_share, "config", "amcl_params.yaml")
        self.loc_proc = self._spawn_ros([
            "ros2", "launch", "nav2_bringup", "localization_launch.py",
            "use_sim_time:=true",
            f"map:={map_yaml}",
            f"params_file:={amcl_params}",
        ], log_path="/tmp/orch_loc.log")
        self.nav_proc = self._spawn_ros([
            "ros2", "launch", "custom_navigation", "custom_nav.launch.py",
            "use_sim_time:=true",
            f"controller_mode:={self.controller_mode}",
            "nav_mode:=localize",
            f"map_yaml:={map_yaml}",
            "auto_initial_pose:=true",
            f"initial_x:={ix}",
            f"initial_y:={iy}",
            f"initial_yaw:={iyaw}",
        ], log_path="/tmp/orch_nav.log")

    def _perform_handover(self) -> None:
        self.handover_in_progress = True
        self._publish_state("saving_map")

        # 1. Stop robot motion
        stop_msg = Bool()
        stop_msg.data = True
        self.stop_pub.publish(stop_msg)

        # 2. Capture final SLAM pose before shutting down SLAM
        slam_pose = lookup_robot_pose(self.tf_buffer, target_frame="map")
        ix, iy, iyaw = slam_pose if slam_pose is not None else (self.initial_x, self.initial_y, self.initial_yaw)

        # 3. Validate saved map
        saved_yaml = f"{self.output_map_prefix}.yaml"
        res = validate_map_yaml(saved_yaml)
        if not res.ok:
            self.get_logger().error(f"Handover aborted — saved map invalid: {res.error}")
            self._publish_state("failed")
            self.handover_in_progress = False
            return

        # 4. Cleanly stop SLAM + exploration stack so no competing map/TF remains
        _terminate_proc(self.nav_proc)
        _terminate_proc(self.slam_proc)
        self.nav_proc = None
        self.slam_proc = None
        time.sleep(1.5)

        # 5. Start map_server + AMCL with validated map and captured pose
        self._start_localize(saved_yaml, ix, iy, iyaw)
        self.handover_in_progress = False

    def _tick(self) -> None:
        if self.active_mode == "mapping" and not self.handover_in_progress:
            if self.exploration_status == "completed":
                self.handover_requested = False
                self._perform_handover()
            elif self.exploration_status == "failed":
                self.handover_requested = False
                self._publish_state("failed")
            elif self.handover_requested and self.exploration_status != "saving_map":
                s = String()
                s.data = "save"
                self.exp_cmd_pub.publish(s)

    def stop_all(self) -> None:
        stop_msg = Bool()
        stop_msg.data = True
        self.stop_pub.publish(stop_msg)
        _terminate_proc(self.nav_proc)
        _terminate_proc(self.slam_proc)
        _terminate_proc(self.loc_proc)
        self.nav_proc = None
        self.slam_proc = None
        self.loc_proc = None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AutoMapOrchestratorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_all()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
