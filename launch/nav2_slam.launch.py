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
    params_file = LaunchConfiguration('params_file')
    slam_params_file = LaunchConfiguration('slam_params_file')
    slam_start_delay = LaunchConfiguration('slam_start_delay')
    nav2_start_delay = LaunchConfiguration('nav2_start_delay')

    default_nav2_params = PathJoinSubstitution([pkg_share, 'config', 'nav2_params.yaml'])
    default_slam_params = PathJoinSubstitution([pkg_share, 'config', 'slam_toolbox.yaml'])
    rviz_config = PathJoinSubstitution([pkg_share, 'rviz', 'display.rviz'])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([pkg_share, 'launch', 'gazebo.launch.py']))
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([slam_share, 'launch', 'online_async_launch.py'])),
        launch_arguments={
            'use_sim_time': 'true',
            'slam_params_file': slam_params_file,
            'autostart': 'true',
            'use_lifecycle_manager': 'false',
        }.items(),
    )

    nav2_nodes = [
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), ('cmd_vel', 'cmd_vel_nav')],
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
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), ('cmd_vel', 'cmd_vel_nav')],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[params_file],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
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
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': True,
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
        Node(
            package='mobile_robot_sim',
            executable='cmd_vel_relay.py',
            name='cmd_vel_relay',
            output='screen',
            parameters=[{
                'input_topic': '/cmd_vel_nav',
                'output_topic': '/cmd_vel',
            }],
        ),
    ]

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
        DeclareLaunchArgument('params_file', default_value=default_nav2_params),
        DeclareLaunchArgument('slam_params_file', default_value=default_slam_params),
        DeclareLaunchArgument('slam_start_delay', default_value='2.0'),
        DeclareLaunchArgument('nav2_start_delay', default_value='7.0'),
        gazebo,
        TimerAction(
            period=slam_start_delay,
            actions=[slam],
        ),
        TimerAction(
            period=nav2_start_delay,
            actions=[*nav2_nodes, rviz],
        ),
    ])
