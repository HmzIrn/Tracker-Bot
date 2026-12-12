import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    world_file = LaunchConfiguration('world').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() in ['true', '1']
    paused = LaunchConfiguration('paused').perform(context).lower() in ['true', '1']

    gz_args = []
    if not paused:
        gz_args.append('-r')
    if headless:
        gz_args.append('-s')
    gz_args.append(f'"{world_file}"')

    ros_gz_sim_share = FindPackageShare('ros_gz_sim').perform(context)
    gz_sim_launch_path = os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch_path),
        launch_arguments={'gz_args': ' '.join(gz_args)}.items(),
    )

    return [gz_sim]


def generate_launch_description():
    default_world = PathJoinSubstitution([
        FindPackageShare('surveillance_sim'),
        'worlds',
        'surveillance_world.sdf'
    ])

    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='camera_bridge',
        arguments=[
            '/surveillance_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/surveillance_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/corner_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/corner_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        output='screen',
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('bridge_clock')),
    )

    rqt_image_view = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        arguments=['/surveillance_camera/image_raw'],
        condition=IfCondition(LaunchConfiguration('rqt')),
    )

    yolo_inference = Node(
        package='vision_perception',
        executable='yolo_node',
        name='yolo_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('yolo')),
    )

    tb3_sim_share = FindPackageShare('nav2_minimal_tb3_sim')
    set_tb3_models_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        PathJoinSubstitution([tb3_sim_share, 'models']),
    )
    set_tb3_share_parent_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        str(Path(os.path.join('/opt/ros/jazzy/share')).resolve()),
    )

    robot_mapping_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('surveillance_sim'),
                'launch',
                'robot_mapping.launch.py',
            ])
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'spawn_robot': LaunchConfiguration('robot'),
            'slam': LaunchConfiguration('slam'),
            'rviz': LaunchConfiguration('rviz'),
            'localization': LaunchConfiguration('localization'),
            'map': LaunchConfiguration('map'),
            'nav': LaunchConfiguration('nav'),
            'nav_mode': LaunchConfiguration('nav_mode'),
            'explore': LaunchConfiguration('explore'),
            'output_map_prefix': LaunchConfiguration('output_map_prefix'),
            'approach_standoff_m': LaunchConfiguration('approach_standoff_m'),
            'controller_mode': LaunchConfiguration('controller_mode'),
            'pil': LaunchConfiguration('pil'),
            'uart_port': LaunchConfiguration('uart_port'),
            'uart_baud': LaunchConfiguration('uart_baud'),
            'pil_output_dir': LaunchConfiguration('pil_output_dir'),
            'rosbridge': LaunchConfiguration('rosbridge'),
            'camera_compression': LaunchConfiguration('camera_compression'),
            'x_pose': LaunchConfiguration('x_pose'),
            'y_pose': LaunchConfiguration('y_pose'),
            'z_pose': LaunchConfiguration('z_pose'),
            'yaw': LaunchConfiguration('yaw'),
        }.items(),
        condition=IfCondition(
            PythonExpression([
                "'",
                LaunchConfiguration('robot'),
                "'.lower() in ['true', '1'] or '",
                LaunchConfiguration('slam'),
                "'.lower() in ['true', '1'] or '",
                LaunchConfiguration('rviz'),
                "'.lower() in ['true', '1'] or '",
                LaunchConfiguration('localization'),
                "'.lower() in ['true', '1'] or '",
                LaunchConfiguration('nav'),
                "'.lower() in ['true', '1'] or '",
                LaunchConfiguration('rosbridge'),
                "'.lower() in ['true', '1']",
            ])
        ),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=default_world,
            description='Path to the SDF world file to load.'
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo in headless/server-only mode (-s, no GUI).'
        ),
        DeclareLaunchArgument(
            'paused',
            default_value='false',
            description='Start simulation paused. If false, passes -r to run on start.'
        ),
        DeclareLaunchArgument(
            'bridge_clock',
            default_value='false',
            description='Bridge /clock from Gazebo to ROS 2 if true.'
        ),
        DeclareLaunchArgument(
            'rqt',
            default_value='false',
            description='Launch rqt_image_view to view the camera feed.'
        ),
        DeclareLaunchArgument(
            'yolo',
            default_value='false',
            description='Start YOLO person tracking and activity classification node.'
        ),
        DeclareLaunchArgument(
            'robot',
            default_value='false',
            description='Spawn TurtleBot3 Waffle and bridge /scan, /odom, /tf, /imu, /cmd_vel.'
        ),
        DeclareLaunchArgument(
            'slam',
            default_value='false',
            description='Start slam_toolbox online_async mapping node.'
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Start RViz2 mapping visualization node.'
        ),
        DeclareLaunchArgument(
            'localization',
            default_value='false',
            description='Start nav2_map_server + nav2_amcl localization using static sim_world map.'
        ),
        DeclareLaunchArgument(
            'map',
            default_value=PathJoinSubstitution([
                FindPackageShare('surveillance_sim'),
                'maps',
                'sim_world.yaml',
            ]),
            description='Static map YAML path for nav2 localization.'
        ),
        DeclareLaunchArgument(
            'nav',
            default_value='false',
            description='Start custom_navigation 3-stage path planning and following stack.'
        ),
        DeclareLaunchArgument(
            'nav_mode',
            default_value='localize',
            description='Navigation mode: localize (AMCL) or slam (SLAM TF).'
        ),
        DeclareLaunchArgument(
            'explore',
            default_value='false',
            description='Start autonomous frontier_explorer_node in SLAM mode.'
        ),
        DeclareLaunchArgument(
            'output_map_prefix',
            default_value='~/maps/auto_map',
            description='Output map prefix for SLAM auto-mapping.'
        ),
        DeclareLaunchArgument(
            'approach_standoff_m',
            default_value='0.75',
            description='Standoff distance for goals (use 0.0 during SLAM exploration).'
        ),
        DeclareLaunchArgument(
            'controller_mode',
            default_value='hybrid',
            description='Controller mode for tb3_mpc_controller: hybrid or mpc.'
        ),
        DeclareLaunchArgument(
            'pil',
            default_value='true',
            description='Run path planning/smoothing on Raspberry Pi 3 over UART (PIL).'
        ),
        DeclareLaunchArgument(
            'uart_port',
            default_value='/dev/ttyUSB0',
            description='Laptop serial device for Pi 3 UART PIL.'
        ),
        DeclareLaunchArgument(
            'uart_baud',
            default_value='115200',
            description='UART baud rate for Pi 3 PIL.'
        ),
        DeclareLaunchArgument(
            'pil_output_dir',
            default_value='~/pil_output',
            description='Local directory where Pi 3 output/ archive is extracted.'
        ),
        DeclareLaunchArgument(
            'camera_compression',
            default_value='true',
            description='Start image compression relays without starting another rosbridge server.',
        ),
        DeclareLaunchArgument(
            'rosbridge',
            default_value='false',
            description='Start rosbridge_websocket server for Flutter GUI communication.'
        ),
        DeclareLaunchArgument(
            'x_pose',
            default_value='6.2',
            description='Initial TurtleBot3 Waffle X position (meters).'
        ),
        DeclareLaunchArgument(
            'y_pose',
            default_value='6.0',
            description='Initial TurtleBot3 Waffle Y position (meters).'
        ),
        DeclareLaunchArgument(
            'z_pose',
            default_value='0.01',
            description='Initial TurtleBot3 Waffle Z position (meters).'
        ),
        DeclareLaunchArgument(
            'yaw',
            default_value='0.0',
            description='Initial TurtleBot3 Waffle yaw orientation (radians).'
        ),
        set_tb3_models_path,
        set_tb3_share_parent_path,
        OpaqueFunction(function=launch_setup),
        camera_bridge,
        clock_bridge,
        rqt_image_view,
        yolo_inference,
        robot_mapping_launch,
    ])
