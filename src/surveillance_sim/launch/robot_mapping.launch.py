import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    surveillance_sim_share = get_package_share_directory('surveillance_sim')
    tb3_sim_share = get_package_share_directory('nav2_minimal_tb3_sim')
    slam_toolbox_share = get_package_share_directory('slam_toolbox')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')
    custom_nav_share = get_package_share_directory('custom_navigation')

    use_sim_time = LaunchConfiguration('use_sim_time')
    namespace = LaunchConfiguration('namespace')
    world_name = LaunchConfiguration('world_name')
    robot_name = LaunchConfiguration('robot_name')
    robot_sdf = LaunchConfiguration('robot_sdf')
    slam_params_file = LaunchConfiguration('slam_params_file')
    amcl_params_file = LaunchConfiguration('amcl_params_file')
    rviz_config = LaunchConfiguration('rviz_config')
    map_yaml = LaunchConfiguration('map')
    controller_mode = LaunchConfiguration('controller_mode')
    camera_compression = LaunchConfiguration('camera_compression')

    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    z_pose = LaunchConfiguration('z_pose')
    yaw = LaunchConfiguration('yaw')

    urdf_path = os.path.join(surveillance_sim_share, 'urdf', 'turtlebot3_waffle.urdf')
    with open(urdf_path, 'r', encoding='utf-8') as infp:
        robot_description = infp.read()

    set_tb3_models_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(tb3_sim_share, 'models'),
    )
    set_tb3_share_parent_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        str(Path(tb3_sim_share).parent.resolve()),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        namespace=namespace,
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'robot_description': robot_description,
            }
        ],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        condition=IfCondition(LaunchConfiguration('spawn_robot')),
    )

    tb3_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='tb3_bridge',
        namespace=namespace,
        parameters=[
            {
                'config_file': os.path.join(
                    surveillance_sim_share, 'config', 'tb3_bridge.yaml'
                ),
                'expand_gz_topic_names': True,
            }
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('spawn_robot')),
    )

    tb3_sensor_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='tb3_sensor_bridge',
        namespace=namespace,
        parameters=[
            {
                'config_file': os.path.join(
                    surveillance_sim_share, 'config', 'tb3_sensor_bridge.yaml'
                ),
                'expand_gz_topic_names': True,
            }
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('spawn_robot')),
    )

    spawn_tb3 = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        namespace=namespace,
        arguments=[
            '-world',
            world_name,
            '-name',
            robot_name,
            '-string',
            Command([
                FindExecutable(name='xacro'),
                ' ',
                'namespace:=',
                namespace,
                ' "',
                robot_sdf,
                '"',
            ]),
            '-x',
            x_pose,
            '-y',
            y_pose,
            '-z',
            z_pose,
            '-Y',
            yaw,
        ],
        condition=IfCondition(LaunchConfiguration('spawn_robot')),
    )

    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_share, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params_file,
            'autostart': 'true',
        }.items(),
        condition=IfCondition(LaunchConfiguration('slam')),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    localization_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, 'launch', 'localization_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': map_yaml,
            'params_file': amcl_params_file,
        }.items(),
        condition=IfCondition(LaunchConfiguration('localization')),
    )

    # Wait until TurtleBot3 finishes spawning (create exits) before starting AMCL/map_server
    # so Gazebo startup CPU spikes do not cause amcl/get_state lifecycle timeouts.
    localization_launch = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_tb3,
            on_exit=[localization_include],
        )
    )

    localization_launch_nospawn = TimerAction(
        period=2.0,
        actions=[localization_include],
        condition=UnlessCondition(LaunchConfiguration('spawn_robot')),
    )

    custom_nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(custom_nav_share, 'launch', 'custom_nav.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'controller_mode': controller_mode,
            'nav_mode': LaunchConfiguration('nav_mode'),
            'map_yaml': map_yaml,
            'initial_x': x_pose,
            'initial_y': y_pose,
            'initial_yaw': yaw,
            'explore': LaunchConfiguration('explore'),
            'output_map_prefix': LaunchConfiguration('output_map_prefix'),
            'approach_standoff_m': LaunchConfiguration('approach_standoff_m'),
            'pil': LaunchConfiguration('pil'),
            'uart_port': LaunchConfiguration('uart_port'),
            'uart_baud': LaunchConfiguration('uart_baud'),
            'pil_output_dir': LaunchConfiguration('pil_output_dir'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('nav')),
    )

    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('rosbridge')),
    )

    tb3_cam_compress_node = Node(
        package='image_transport',
        executable='republish',
        name='tb3_cam_compress',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'in_transport': 'raw',
            'out_transport': 'compressed',
        }],
        remappings=[
            ('in', '/tb3_camera/image_raw'),
            ('out/compressed', '/tb3_camera/image_raw/compressed'),
        ],
        condition=IfCondition(camera_compression),
    )

    legacy_cam_compress_node = Node(
        package='image_transport',
        executable='republish',
        name='legacy_tb3_cam_compress',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'in_transport': 'raw',
            'out_transport': 'compressed',
        }],
        remappings=[
            ('in', '/tb3_camera/image_raw'),
            ('out/compressed', '/camera/image_raw/compressed'),
        ],
        condition=IfCondition(camera_compression),
    )

    overhead_cam_compress_node = Node(
        package='image_transport',
        executable='republish',
        name='overhead_cam_compress',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'in_transport': 'raw',
            'out_transport': 'compressed',
        }],
        remappings=[
            ('in', '/surveillance_camera/image_raw'),
            ('out/compressed', '/surveillance_camera/image_raw/compressed'),
        ],
        condition=IfCondition(camera_compression),
    )

    corner_cam_compress_node = Node(
        package='image_transport',
        executable='republish',
        name='corner_cam_compress',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'in_transport': 'raw',
            'out_transport': 'compressed',
        }],
        remappings=[
            ('in', '/corner_camera/image_raw'),
            ('out/compressed', '/corner_camera/image_raw/compressed'),
        ],
        condition=IfCondition(camera_compression),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true.',
        ),
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Optional robot namespace.',
        ),
        DeclareLaunchArgument(
            'world_name',
            default_value='surveillance_world',
            description='Target Gazebo world name for robot spawning.',
        ),
        DeclareLaunchArgument(
            'robot_name',
            default_value='turtlebot3_waffle',
            description='Gazebo model name for the spawned TurtleBot3 Waffle.',
        ),
        DeclareLaunchArgument(
            'robot_sdf',
            default_value=os.path.join(surveillance_sim_share, 'urdf', 'gz_waffle.sdf.xacro'),
            description='Path to TurtleBot3 Waffle Gazebo SDF xacro (with onboard RGB camera).',
        ),
        DeclareLaunchArgument(
            'x_pose',
            default_value='6.2',
            description='Initial robot X position in world coordinates (meters).',
        ),
        DeclareLaunchArgument(
            'y_pose',
            default_value='6.0',
            description='Initial robot Y position in world coordinates (meters).',
        ),
        DeclareLaunchArgument(
            'z_pose',
            default_value='0.01',
            description='Initial robot Z position in world coordinates (meters).',
        ),
        DeclareLaunchArgument(
            'yaw',
            default_value='0.0',
            description='Initial robot yaw orientation in radians.',
        ),
        DeclareLaunchArgument(
            'spawn_robot',
            default_value='true',
            description='Spawn TurtleBot3 Waffle, robot_state_publisher, and tb3_bridge.',
        ),
        DeclareLaunchArgument(
            'slam',
            default_value='true',
            description='Start slam_toolbox online_async mapping node.',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Start RViz2 mapping visualization node.',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(
                surveillance_sim_share, 'config', 'slam_params.yaml'
            ),
            description='Full path to slam_toolbox parameters YAML file.',
        ),
        DeclareLaunchArgument(
            'amcl_params_file',
            default_value=os.path.join(
                surveillance_sim_share, 'config', 'amcl_params.yaml'
            ),
            description='Full path to AMCL + map_server parameters YAML file.',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(
                surveillance_sim_share, 'rviz', 'mapping.rviz'
            ),
            description='Full path to RViz2 configuration file.',
        ),
        DeclareLaunchArgument(
            'localization',
            default_value='false',
            description='Start nav2_map_server + nav2_amcl localization using the static map.',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(
                surveillance_sim_share, 'maps', 'sim_world.yaml'
            ),
            description='Full path to static YAML map for nav2_map_server + AMCL.',
        ),
        DeclareLaunchArgument(
            'nav',
            default_value='false',
            description='Start custom_navigation 3-stage stack (planner, smoother, controller).',
        ),
        DeclareLaunchArgument(
            'nav_mode',
            default_value='localize',
            description='Navigation pose mode: localize (AMCL) or slam (SLAM TF).',
        ),
        DeclareLaunchArgument(
            'explore',
            default_value='false',
            description='Start autonomous frontier_explorer_node during SLAM mapping.',
        ),
        DeclareLaunchArgument(
            'output_map_prefix',
            default_value='~/maps/auto_map',
            description='Output map path prefix (without .yaml/.pgm) for auto-mapping.',
        ),
        DeclareLaunchArgument(
            'approach_standoff_m',
            default_value='0.75',
            description='Standoff distance in front of human goal (0.0 for exploration).',
        ),
        DeclareLaunchArgument(
            'controller_mode',
            default_value='hybrid',
            description='Path-following controller mode: hybrid or mpc.',
        ),
        DeclareLaunchArgument(
            'pil',
            default_value='true',
            description='Run path planning/smoothing on Raspberry Pi 3 over UART (PIL).',
        ),
        DeclareLaunchArgument(
            'uart_port',
            default_value='/dev/ttyUSB0',
            description='Laptop serial device for Pi 3 UART PIL.',
        ),
        DeclareLaunchArgument(
            'uart_baud',
            default_value='115200',
            description='UART baud rate for Pi 3 PIL.',
        ),
        DeclareLaunchArgument(
            'pil_output_dir',
            default_value='~/pil_output',
            description='Local directory where Pi 3 output/ archive is extracted.',
        ),
        DeclareLaunchArgument(
            'camera_compression',
            default_value='true',
            description='Start robot, overhead, and corner camera compression relays.',
        ),
        DeclareLaunchArgument(
            'rosbridge',
            default_value='false',
            description='Start rosbridge_websocket server for Flutter GUI connection.',
        ),
        set_tb3_models_path,
        set_tb3_share_parent_path,
        robot_state_publisher,
        tb3_bridge,
        tb3_sensor_bridge,
        spawn_tb3,
        slam_toolbox_launch,
        localization_launch,
        localization_launch_nospawn,
        custom_nav_launch,
        rosbridge_node,
        tb3_cam_compress_node,
        legacy_cam_compress_node,
        overhead_cam_compress_node,
        corner_cam_compress_node,
        rviz_node,
    ])
