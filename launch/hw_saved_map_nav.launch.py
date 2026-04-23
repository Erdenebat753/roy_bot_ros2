from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('mobile_robot_sim')

    use_rviz = LaunchConfiguration('use_rviz')
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    set_initial_pose = LaunchConfiguration('set_initial_pose')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')
    use_robot_state_publisher = LaunchConfiguration('use_robot_state_publisher')
    localization_manager_start_delay = LaunchConfiguration('localization_manager_start_delay')
    navigation_manager_start_delay = LaunchConfiguration('navigation_manager_start_delay')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    scan_topic = LaunchConfiguration('scan_topic')
    relay_input_topic = '/cmd_vel_nav'
    use_depth_camera_scan = LaunchConfiguration('use_depth_camera_scan')
    depth_image_topic = LaunchConfiguration('depth_image_topic')
    depth_camera_info_topic = LaunchConfiguration('depth_camera_info_topic')
    depth_scan_topic = LaunchConfiguration('depth_scan_topic')
    depth_scan_range_min = LaunchConfiguration('depth_scan_range_min')
    depth_scan_range_max = LaunchConfiguration('depth_scan_range_max')
    depth_scan_height = LaunchConfiguration('depth_scan_height')

    rviz_config = PathJoinSubstitution([pkg_share, 'rviz', 'display.rviz'])
    default_nav2_params = PathJoinSubstitution([pkg_share, 'config', 'nav2_params_hw.yaml'])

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

    localization_nodes = [
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[params_file, {'yaml_filename': map_file}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[params_file, {
                'set_initial_pose': set_initial_pose,
                'initial_pose.x': x,
                'initial_pose.y': y,
                'initial_pose.z': z,
                'initial_pose.yaw': yaw,
            }],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
                ('scan', scan_topic),
                ('odom', odom_topic),
            ],
        ),
    ]
    localization_manager = TimerAction(
        period=localization_manager_start_delay,
        actions=[
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                parameters=[{
                    'use_sim_time': False,
                    'autostart': True,
                    'node_names': ['map_server', 'amcl'],
                }],
            ),
        ],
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
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), ('odom', odom_topic)],
        ),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=[params_file],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ),
    ]
    cmd_vel_relay = Node(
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
    )
    navigation_manager = TimerAction(
        period=navigation_manager_start_delay,
        actions=[
            Node(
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
            ),
        ],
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
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_robot_state_publisher', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_nav2_params),
        DeclareLaunchArgument('set_initial_pose', default_value='false'),
        DeclareLaunchArgument('localization_manager_start_delay', default_value='2.0'),
        DeclareLaunchArgument('navigation_manager_start_delay', default_value='4.0'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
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
        *localization_nodes,
        *nav2_nodes,
        cmd_vel_relay,
        localization_manager,
        navigation_manager,
        rviz,
    ])
