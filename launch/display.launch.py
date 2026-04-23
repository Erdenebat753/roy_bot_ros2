from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_joint_state_publisher_gui = LaunchConfiguration('use_joint_state_publisher_gui')
    use_rviz = LaunchConfiguration('use_rviz')
    xacro_file = PathJoinSubstitution(
        [FindPackageShare('mobile_robot_sim'), 'urdf', 'robot.urdf.xacro']
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare('mobile_robot_sim'), 'rviz', 'model.rviz']
    )

    robot_description = Command([FindExecutable(name='xacro'), ' ', xacro_file])

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        condition=IfCondition(use_joint_state_publisher_gui),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
        output='screen',
        additional_env={
            'QT_SCALE_FACTOR': '1',
            'QT_SCREEN_SCALE_FACTORS': '1',
            'QT_AUTO_SCREEN_SCALE_FACTOR': '0',
        },
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_joint_state_publisher_gui', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        robot_state_publisher,
        joint_state_publisher_gui,
        rviz,
    ])
