from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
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
    slam_params_file = LaunchConfiguration('slam_params_file')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    relay_input_topic = LaunchConfiguration('relay_input_topic')

    rviz_config = PathJoinSubstitution([pkg_share, 'rviz', 'display.rviz'])
    default_slam_params = PathJoinSubstitution([pkg_share, 'config', 'slam_toolbox_hw.yaml'])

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
        DeclareLaunchArgument('slam_params_file', default_value=default_slam_params),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('relay_input_topic', default_value='/cmd_vel_nav'),
        hardware_bringup,
        slam,
        cmd_vel_relay,
        rviz,
    ])
