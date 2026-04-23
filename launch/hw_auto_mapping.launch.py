from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('mobile_robot_sim')
    slam_share = FindPackageShare('slam_toolbox')

    use_rviz = LaunchConfiguration('use_rviz')
    use_robot_state_publisher = LaunchConfiguration('use_robot_state_publisher')
    params_file = LaunchConfiguration('params_file')
    slam_params_file = LaunchConfiguration('slam_params_file')
    slam_start_delay = LaunchConfiguration('slam_start_delay')
    nav2_start_delay = LaunchConfiguration('nav2_start_delay')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    scan_topic = LaunchConfiguration('scan_topic')
    use_depth_camera_scan = LaunchConfiguration('use_depth_camera_scan')
    depth_image_topic = LaunchConfiguration('depth_image_topic')
    depth_camera_info_topic = LaunchConfiguration('depth_camera_info_topic')
    depth_scan_topic = LaunchConfiguration('depth_scan_topic')
    depth_scan_range_min = LaunchConfiguration('depth_scan_range_min')
    depth_scan_range_max = LaunchConfiguration('depth_scan_range_max')
    depth_scan_height = LaunchConfiguration('depth_scan_height')
    relay_input_topic = '/cmd_vel_nav'

    default_nav2_params = PathJoinSubstitution([pkg_share, 'config', 'nav2_params_hw.yaml'])
    default_slam_params = PathJoinSubstitution([pkg_share, 'config', 'slam_toolbox_hw.yaml'])
    rviz_config = PathJoinSubstitution([pkg_share, 'rviz', 'display.rviz'])

    hardware_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_share, 'launch', 'hardware_bringup.launch.py'])
        ),
        condition=IfCondition(use_robot_state_publisher),
        launch_arguments={
            'enable_rviz': 'false',
            'enable_joint_state_publisher': 'false',
            'enable_joint_state_publisher_gui': 'false',
            'enable_hardware_bridge': 'false',
        }.items(),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([slam_share, 'launch', 'online_async_launch.py'])
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'slam_params_file': slam_params_file,
            'autostart': 'true',
            'use_lifecycle_manager': 'false',
        }.items(),
    )

    depth_camera_scan = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='depthimage_to_laserscan',
        output='screen',
        condition=IfCondition(use_depth_camera_scan),
        remappings=[
            ('depth', depth_image_topic),
            ('depth_camera_info', depth_camera_info_topic),
            ('scan', depth_scan_topic),
        ],
        parameters=[{
            'scan_time': 0.067,
            'range_min': depth_scan_range_min,
            'range_max': depth_scan_range_max,
            'scan_height': depth_scan_height,
            'output_frame': 'camera_depth_frame',
        }],
    )

    nav2_nodes = [
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
                ('cmd_vel', relay_input_topic),
                ('odom', odom_topic),
            ],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[params_file],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=[params_file],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[params_file],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
                ('cmd_vel', relay_input_topic),
                ('odom', odom_topic),
            ],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[params_file],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
                ('odom', odom_topic),
                ('scan', scan_topic),
            ],
        ),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=[params_file],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ),
        Node(
            package='mobile_robot_sim',
            executable='cmd_vel_relay.py',
            name='cmd_vel_relay',
            output='screen',
            parameters=[{
                'input_topic': relay_input_topic,
                'output_topic': cmd_vel_topic,
                'enable_bumper_safety': True,
                'enable_led_feedback': True,
            }],
        ),
    ]

    navigation_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': [
                'controller_server',
                'planner_server',
                'smoother_server',
                'behavior_server',
                'bt_navigator',
                'waypoint_follower',
            ],
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(use_rviz),
        additional_env={
            'QT_SCALE_FACTOR': '1',
            'QT_SCREEN_SCALE_FACTORS': '1',
            'QT_AUTO_SCREEN_SCALE_FACTOR': '0',
            'LIBGL_ALWAYS_SOFTWARE': '1',
            'QT_XCB_FORCE_SOFTWARE_OPENGL': '1',
            'QT_OPENGL': 'software',
        },
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_robot_state_publisher', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_nav2_params),
        DeclareLaunchArgument('slam_params_file', default_value=default_slam_params),
        DeclareLaunchArgument('slam_start_delay', default_value='2.0'),
        DeclareLaunchArgument('nav2_start_delay', default_value='7.0'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('use_depth_camera_scan', default_value='false'),
        DeclareLaunchArgument(
            'depth_image_topic',
            default_value='/camera/camera/depth/image_rect_raw',
        ),
        DeclareLaunchArgument(
            'depth_camera_info_topic',
            default_value='/camera/camera/depth/camera_info',
        ),
        DeclareLaunchArgument('depth_scan_topic', default_value='/camera_scan'),
        DeclareLaunchArgument('depth_scan_range_min', default_value='0.15'),
        DeclareLaunchArgument('depth_scan_range_max', default_value='1.5'),
        DeclareLaunchArgument('depth_scan_height', default_value='10'),
        hardware_bringup,
        depth_camera_scan,
        TimerAction(
            period=slam_start_delay,
            actions=[slam],
        ),
        TimerAction(
            period=nav2_start_delay,
            actions=[*nav2_nodes, navigation_manager, rviz],
        ),
    ])
