#!/usr/bin/env python3

import math
from array import array

import rclpy
from builtin_interfaces.msg import Time
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan


class FakeSensorsNode(Node):
    def __init__(self) -> None:
        super().__init__('fake_sensors')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('depth_image_topic', '/camera/depth/image_raw')
        self.declare_parameter('depth_info_topic', '/camera/depth/camera_info')
        self.declare_parameter('scan_frame', 'lidar_link')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('depth_frame', 'depth_camera_optical_frame')
        self.declare_parameter('scan_rate', 10.0)
        self.declare_parameter('imu_rate', 50.0)
        self.declare_parameter('depth_rate', 10.0)
        self.declare_parameter('depth_width', 160)
        self.declare_parameter('depth_height', 120)

        self.scan_topic = self.get_parameter('scan_topic').value
        self.imu_topic = self.get_parameter('imu_topic').value
        self.depth_image_topic = self.get_parameter('depth_image_topic').value
        self.depth_info_topic = self.get_parameter('depth_info_topic').value
        self.scan_frame = self.get_parameter('scan_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value
        self.depth_frame = self.get_parameter('depth_frame').value
        self.depth_width = int(self.get_parameter('depth_width').value)
        self.depth_height = int(self.get_parameter('depth_height').value)

        self.scan_pub = self.create_publisher(LaserScan, self.scan_topic, 10)
        self.imu_pub = self.create_publisher(Imu, self.imu_topic, 20)
        self.depth_pub = self.create_publisher(Image, self.depth_image_topic, 10)
        self.depth_info_pub = self.create_publisher(CameraInfo, self.depth_info_topic, 10)

        self.start_time = self.get_clock().now()
        self.depth_template = self._make_depth_template()

        self.create_timer(1.0 / float(self.get_parameter('scan_rate').value), self.publish_scan)
        self.create_timer(1.0 / float(self.get_parameter('imu_rate').value), self.publish_imu)
        self.create_timer(1.0 / float(self.get_parameter('depth_rate').value), self.publish_depth)

    def _stamp(self) -> Time:
        return self.get_clock().now().to_msg()

    def _elapsed(self) -> float:
        return (self.get_clock().now() - self.start_time).nanoseconds / 1e9

    def _make_depth_template(self) -> array:
        data = array('f')
        for v in range(self.depth_height):
            for u in range(self.depth_width):
                ripple = 0.03 * math.sin(u * 0.08)
                slope = 0.002 * (v - self.depth_height / 2.0)
                data.append(1.2 + ripple + slope)
        return data

    def publish_scan(self) -> None:
        t = self._elapsed()
        msg = LaserScan()
        msg.header.stamp = self._stamp()
        msg.header.frame_id = self.scan_frame
        msg.angle_min = -math.pi
        msg.angle_max = math.pi
        msg.angle_increment = math.radians(1.0)
        msg.time_increment = 0.0
        msg.scan_time = 0.1
        msg.range_min = 0.12
        msg.range_max = 8.0

        ranges = []
        angle = msg.angle_min
        while angle <= msg.angle_max + 1e-6:
            base = 2.8 + 0.15 * math.sin(3.0 * angle + 0.7 * t)
            if -0.35 <= angle <= 0.35:
                obstacle = 1.1 + 0.08 * math.sin(2.0 * t)
                value = min(base, obstacle)
            else:
                value = base
            ranges.append(max(msg.range_min, min(msg.range_max, value)))
            angle += msg.angle_increment
        msg.ranges = ranges
        msg.intensities = [120.0] * len(ranges)
        self.scan_pub.publish(msg)

    def publish_imu(self) -> None:
        t = self._elapsed()
        msg = Imu()
        msg.header.stamp = self._stamp()
        msg.header.frame_id = self.imu_frame
        yaw = 0.08 * math.sin(0.6 * t)
        msg.orientation.w = math.cos(yaw / 2.0)
        msg.orientation.z = math.sin(yaw / 2.0)
        msg.angular_velocity.z = 0.05 * math.cos(0.6 * t)
        msg.linear_acceleration.x = 0.12 * math.sin(1.2 * t)
        msg.linear_acceleration.y = 0.04 * math.cos(0.8 * t)
        msg.linear_acceleration.z = 9.81
        msg.orientation_covariance = [0.02, 0.0, 0.0, 0.0, 0.02, 0.0, 0.0, 0.0, 0.04]
        msg.angular_velocity_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.02]
        msg.linear_acceleration_covariance = [0.05, 0.0, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0, 0.08]
        self.imu_pub.publish(msg)

    def publish_depth(self) -> None:
        t = self._elapsed()
        msg = Image()
        msg.header.stamp = self._stamp()
        msg.header.frame_id = self.depth_frame
        msg.height = self.depth_height
        msg.width = self.depth_width
        msg.encoding = '32FC1'
        msg.is_bigendian = False
        msg.step = self.depth_width * 4

        data = array('f', self.depth_template)
        front_patch = 0.4 + 0.05 * math.sin(1.4 * t)
        center_u = self.depth_width // 2
        center_v = self.depth_height // 2
        for v in range(center_v - 12, center_v + 12):
            for u in range(center_u - 20, center_u + 20):
                idx = v * self.depth_width + u
                data[idx] = front_patch

        msg.data = data.tobytes()
        self.depth_pub.publish(msg)

        info = CameraInfo()
        info.header = msg.header
        info.width = self.depth_width
        info.height = self.depth_height
        fx = 140.0
        fy = 140.0
        cx = self.depth_width / 2.0
        cy = self.depth_height / 2.0
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.distortion_model = 'plumb_bob'
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.depth_info_pub.publish(info)


def main() -> None:
    rclpy.init()
    node = FakeSensorsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
