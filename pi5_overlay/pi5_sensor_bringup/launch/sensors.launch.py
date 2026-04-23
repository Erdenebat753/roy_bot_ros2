from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    lidar_port_default = '/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_6a8ad9ffea73ef1190e3c68c8fcc3fa0-if00-port0'

    camera_namespace = LaunchConfiguration('camera_namespace')
    camera_name = LaunchConfiguration('camera_name')

    return LaunchDescription([
        DeclareLaunchArgument('camera_enabled', default_value='true'),
        DeclareLaunchArgument('camera_namespace', default_value='camera'),
        DeclareLaunchArgument('camera_name', default_value='camera'),
        DeclareLaunchArgument('pointcloud_enable', default_value='false'),
        DeclareLaunchArgument('align_depth_enable', default_value='false'),
        DeclareLaunchArgument('color_enabled', default_value='false'),
        DeclareLaunchArgument('depth_profile', default_value='424x240x15'),
        DeclareLaunchArgument('color_profile', default_value='640x480x15'),
        DeclareLaunchArgument('lidar_enabled', default_value='true'),
        DeclareLaunchArgument('lidar_serial_port', default_value=lidar_port_default),
        DeclareLaunchArgument('lidar_baudrate', default_value='460800'),
        DeclareLaunchArgument('lidar_frame_id', default_value='laser'),
        DeclareLaunchArgument('lidar_inverted', default_value='false'),
        DeclareLaunchArgument('lidar_angle_compensate', default_value='true'),
        DeclareLaunchArgument('lidar_scan_mode', default_value='Standard'),
        DeclareLaunchArgument('filtered_obstacles_enable', default_value='true'),
        DeclareLaunchArgument('filtered_obstacles_input_topic', default_value='camera/depth/color/points'),
        DeclareLaunchArgument('filtered_obstacles_output_topic', default_value='depth/obstacles'),
        DeclareLaunchArgument('filtered_obstacles_min_range_m', default_value='0.15'),
        DeclareLaunchArgument('filtered_obstacles_max_range_m', default_value='1.35'),
        DeclareLaunchArgument('filtered_obstacles_max_abs_x_m', default_value='0.65'),
        DeclareLaunchArgument('filtered_obstacles_min_y_m', default_value='-0.25'),
        DeclareLaunchArgument('filtered_obstacles_max_y_m', default_value='0.30'),
        DeclareLaunchArgument('filtered_obstacles_row_stride', default_value='12'),
        DeclareLaunchArgument('filtered_obstacles_col_stride', default_value='12'),
        DeclareLaunchArgument('filtered_obstacles_max_points', default_value='220'),
        DeclareLaunchArgument('filtered_obstacles_max_publish_hz', default_value='3.0'),

        Node(
            condition=IfCondition(LaunchConfiguration('camera_enabled')),
            package='realsense2_camera',
            executable='realsense2_camera_node',
            namespace=camera_namespace,
            name=camera_name,
            output='screen',
            emulate_tty=True,
            parameters=[{
                'enable_color': LaunchConfiguration('color_enabled'),
                'enable_depth': True,
                'enable_infra1': False,
                'enable_infra2': False,
                'enable_gyro': False,
                'enable_accel': False,
                'rgb_camera.color_profile': LaunchConfiguration('color_profile'),
                'depth_module.depth_profile': LaunchConfiguration('depth_profile'),
                'pointcloud.enable': LaunchConfiguration('pointcloud_enable'),
                'align_depth.enable': LaunchConfiguration('align_depth_enable'),
            }],
        ),

        Node(
            condition=IfCondition(LaunchConfiguration('filtered_obstacles_enable')),
            package='pi5_sensor_bringup',
            executable='depth_obstacle_cloud',
            namespace=camera_namespace,
            name='depth_obstacle_cloud',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'camera_node_name': '/camera/camera',
                'input_topic': LaunchConfiguration('filtered_obstacles_input_topic'),
                'output_topic': LaunchConfiguration('filtered_obstacles_output_topic'),
                'min_range_m': LaunchConfiguration('filtered_obstacles_min_range_m'),
                'max_range_m': LaunchConfiguration('filtered_obstacles_max_range_m'),
                'max_abs_x_m': LaunchConfiguration('filtered_obstacles_max_abs_x_m'),
                'min_y_m': LaunchConfiguration('filtered_obstacles_min_y_m'),
                'max_y_m': LaunchConfiguration('filtered_obstacles_max_y_m'),
                'row_stride': LaunchConfiguration('filtered_obstacles_row_stride'),
                'col_stride': LaunchConfiguration('filtered_obstacles_col_stride'),
                'max_points': LaunchConfiguration('filtered_obstacles_max_points'),
                'max_publish_hz': LaunchConfiguration('filtered_obstacles_max_publish_hz'),
            }],
        ),

        Node(
            condition=IfCondition(LaunchConfiguration('lidar_enabled')),
            package='rplidar_ros',
            executable='rplidar_node',
            name='rplidar_node',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'channel_type': 'serial',
                'serial_port': LaunchConfiguration('lidar_serial_port'),
                'serial_baudrate': LaunchConfiguration('lidar_baudrate'),
                'frame_id': LaunchConfiguration('lidar_frame_id'),
                'inverted': LaunchConfiguration('lidar_inverted'),
                'angle_compensate': LaunchConfiguration('lidar_angle_compensate'),
                'scan_mode': LaunchConfiguration('lidar_scan_mode'),
            }],
        ),
    ])
