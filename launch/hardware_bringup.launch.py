from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    enable_rviz = LaunchConfiguration('enable_rviz')
    enable_joint_state_publisher = LaunchConfiguration('enable_joint_state_publisher')
    enable_joint_state_publisher_gui = LaunchConfiguration('enable_joint_state_publisher_gui')
    enable_hardware_bridge = LaunchConfiguration('enable_hardware_bridge')
    i2c_bus = LaunchConfiguration('i2c_bus')
    encoder_counts_per_revolution = LaunchConfiguration('encoder_counts_per_revolution')
    max_linear_speed_mps = LaunchConfiguration('max_linear_speed_mps')

    pkg_share = FindPackageShare('mobile_robot_sim')
    xacro_file = PathJoinSubstitution([pkg_share, 'urdf', 'robot.urdf.xacro'])
    rviz_config = PathJoinSubstitution([pkg_share, 'rviz', 'display.rviz'])

    robot_description = Command([
        FindExecutable(name='xacro'),
        ' ',
        xacro_file,
        ' use_gazebo_plugins:=false',
    ])

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }],
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        condition=IfCondition(enable_joint_state_publisher),
        parameters=[{
            'use_sim_time': False,
            'rate': 15.0,
        }],
    )

    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        condition=IfCondition(enable_joint_state_publisher_gui),
    )

    hardware_bridge = Node(
        package='mobile_robot_sim',
        executable='robot_hw_bridge.py',
        output='screen',
        condition=IfCondition(enable_hardware_bridge),
        parameters=[{
            'i2c_bus': i2c_bus,
            'encoder_counts_per_revolution': encoder_counts_per_revolution,
            'max_linear_speed_mps': max_linear_speed_mps,
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(enable_rviz),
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
        DeclareLaunchArgument('enable_rviz', default_value='false'),
        DeclareLaunchArgument('enable_joint_state_publisher', default_value='false'),
        DeclareLaunchArgument('enable_joint_state_publisher_gui', default_value='false'),
        DeclareLaunchArgument('enable_hardware_bridge', default_value='true'),
        DeclareLaunchArgument('i2c_bus', default_value='1'),
        DeclareLaunchArgument('encoder_counts_per_revolution', default_value='1320.0'),
        DeclareLaunchArgument('max_linear_speed_mps', default_value='0.35'),
        robot_state_publisher,
        joint_state_publisher,
        joint_state_publisher_gui,
        hardware_bridge,
        rviz,
    ])
