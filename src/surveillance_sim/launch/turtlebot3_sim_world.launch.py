import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    surveillance_sim_share = get_package_share_directory('surveillance_sim')
    tb3_gazebo_share = get_package_share_directory('turtlebot3_gazebo')

    declare_headless = DeclareLaunchArgument(
        'headless', default_value='false',
        description='Run Gazebo server-only (no GUI).')
    declare_x = DeclareLaunchArgument(
        'x_pose', default_value='6.2',
        description='Robot spawn X (m).')
    declare_y = DeclareLaunchArgument(
        'y_pose', default_value='6.0',
        description='Robot spawn Y (m).')
    declare_clock = DeclareLaunchArgument(
        'bridge_clock', default_value='true',
        description='Bridge /clock for nodes using simulation time.')

    set_gz_resource = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(tb3_gazebo_share, 'models'),
    )

    surveillance_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                surveillance_sim_share,
                'launch',
                'surveillance_world.launch.py',
            )
        ),
        launch_arguments={
            'headless': LaunchConfiguration('headless'),
            'bridge_clock': LaunchConfiguration('bridge_clock'),
        }.items(),
    )

    spawn_turtlebot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                tb3_gazebo_share,
                'launch',
                'spawn_turtlebot3.launch.py',
            )
        ),
        launch_arguments={
            'x_pose': LaunchConfiguration('x_pose'),
            'y_pose': LaunchConfiguration('y_pose'),
        }.items(),
    )

    robot_state_pub = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                tb3_gazebo_share,
                'launch',
                'robot_state_publisher.launch.py',
            )
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    return LaunchDescription([
        declare_headless,
        declare_x,
        declare_y,
        declare_clock,
        set_gz_resource,
        surveillance_world,
        spawn_turtlebot,
        robot_state_pub,
    ])
