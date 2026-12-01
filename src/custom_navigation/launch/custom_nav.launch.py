"""Launch the 3-stage custom navigation stack (planner -> smoother -> controller)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("custom_navigation")
    default_params = os.path.join(pkg_share, "config", "nav_params.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    controller_mode = LaunchConfiguration("controller_mode")
    use_scan_shield = LaunchConfiguration("use_scan_shield")
    nav_mode = LaunchConfiguration("nav_mode")
    map_yaml = LaunchConfiguration("map_yaml")
    auto_initial_pose = LaunchConfiguration("auto_initial_pose")
    initial_x = LaunchConfiguration("initial_x")
    initial_y = LaunchConfiguration("initial_y")
    initial_yaw = LaunchConfiguration("initial_yaw")

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("controller_mode", default_value="hybrid"),
        DeclareLaunchArgument("use_scan_shield", default_value="true"),
        DeclareLaunchArgument("nav_mode", default_value="localize"),
        DeclareLaunchArgument("map_yaml", default_value=""),
        DeclareLaunchArgument("auto_initial_pose", default_value="true"),
        DeclareLaunchArgument("initial_x", default_value="6.2"),
        DeclareLaunchArgument("initial_y", default_value="6.0"),
        DeclareLaunchArgument("initial_yaw", default_value="0.0"),
        Node(
            package="custom_navigation",
            executable="bringup_gate_node",
            name="bringup_gate_node",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "nav_mode": nav_mode,
                "map_yaml": map_yaml,
                "auto_initial_pose": auto_initial_pose,
                "initial_x": initial_x,
                "initial_y": initial_y,
                "initial_yaw": initial_yaw,
            }],
        ),
        Node(
            package="custom_navigation",
            executable="planner_node",
            name="planner_node",
            output="screen",
            parameters=[default_params, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="custom_navigation",
            executable="smoother_node",
            name="smoother_node",
            output="screen",
            parameters=[default_params, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="custom_navigation",
            executable="tb3_mpc_controller",
            name="tb3_mpc_controller",
            output="screen",
            parameters=[
                default_params,
                {
                    "use_sim_time": use_sim_time,
                    "controller_mode": controller_mode,
                    "use_scan_shield": use_scan_shield,
                },
            ],
        ),
    ])
