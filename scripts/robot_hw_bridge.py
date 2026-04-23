#!/usr/bin/env python3

import ctypes
import fcntl
import math
import os
import struct
from dataclasses import dataclass
from typing import Optional

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from tf2_ros import TransformBroadcaster


I2C_SLAVE = 0x0703
I2C_RDWR = 0x0707
I2C_M_RD = 0x0001
GRAVITY = 9.80665


class I2CMsg(ctypes.Structure):
    _fields_ = [
        ("addr", ctypes.c_uint16),
        ("flags", ctypes.c_uint16),
        ("len", ctypes.c_uint16),
        ("buf", ctypes.c_void_p),
    ]


class I2CRdwrIoctlData(ctypes.Structure):
    _fields_ = [
        ("msgs", ctypes.POINTER(I2CMsg)),
        ("nmsgs", ctypes.c_uint32),
    ]


class LinuxI2CDevice:
    def __init__(self, bus_index: int, address: int) -> None:
        self.address = address
        self.path = f"/dev/i2c-{bus_index}"
        self.fd = os.open(self.path, os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, self.address)

    def close(self) -> None:
        os.close(self.fd)

    def write(self, payload: bytes) -> None:
        os.write(self.fd, payload)

    def read(self, length: int) -> bytes:
        return os.read(self.fd, length)

    def write_then_read(self, write_payload: bytes, read_length: int) -> bytes:
        write_buf = ctypes.create_string_buffer(write_payload, len(write_payload))
        read_buf = ctypes.create_string_buffer(read_length)
        messages = (I2CMsg * 2)()
        messages[0] = I2CMsg(
            addr=self.address,
            flags=0,
            len=len(write_payload),
            buf=ctypes.cast(write_buf, ctypes.c_void_p),
        )
        messages[1] = I2CMsg(
            addr=self.address,
            flags=I2C_M_RD,
            len=read_length,
            buf=ctypes.cast(read_buf, ctypes.c_void_p),
        )
        ioctl_data = I2CRdwrIoctlData(msgs=messages, nmsgs=2)
        fcntl.ioctl(self.fd, I2C_RDWR, ioctl_data)
        return read_buf.raw


@dataclass
class ImuSample:
    ax: float
    ay: float
    az: float
    gx: float
    gy: float
    gz: float


class RobotHardwareBridge(Node):
    def __init__(self) -> None:
        super().__init__("robot_hw_bridge")

        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("imu_frame", "imu_link")
        self.declare_parameter("left_joint_name", "left_wheel_joint")
        self.declare_parameter("right_joint_name", "right_wheel_joint")
        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("arduino_address", 0x08)
        self.declare_parameter("imu_address", 0x68)
        self.declare_parameter("poll_rate_hz", 50.0)
        self.declare_parameter("cmd_timeout_sec", 1.0)
        self.declare_parameter("wheel_radius_m", 0.0335)
        self.declare_parameter("wheel_separation_m", 0.28552678)
        self.declare_parameter("encoder_counts_per_revolution", 1320.0)
        self.declare_parameter("max_linear_speed_mps", 0.35)
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("use_imu_for_odom_heading", True)

        self.cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.imu_topic = str(self.get_parameter("imu_topic").value)
        self.joint_states_topic = str(self.get_parameter("joint_states_topic").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.imu_frame = str(self.get_parameter("imu_frame").value)
        self.left_joint_name = str(self.get_parameter("left_joint_name").value)
        self.right_joint_name = str(self.get_parameter("right_joint_name").value)
        self.i2c_bus = int(self.get_parameter("i2c_bus").value)
        self.arduino_address = int(self.get_parameter("arduino_address").value)
        self.imu_address = int(self.get_parameter("imu_address").value)
        self.poll_rate_hz = float(self.get_parameter("poll_rate_hz").value)
        self.cmd_timeout_sec = float(self.get_parameter("cmd_timeout_sec").value)
        self.wheel_radius = float(self.get_parameter("wheel_radius_m").value)
        self.wheel_separation = float(self.get_parameter("wheel_separation_m").value)
        self.encoder_counts_per_revolution = float(
            self.get_parameter("encoder_counts_per_revolution").value
        )
        self.max_linear_speed = float(self.get_parameter("max_linear_speed_mps").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.use_imu_for_odom_heading = bool(
            self.get_parameter("use_imu_for_odom_heading").value
        )

        self.cmd_sub = self.create_subscription(Twist, self.cmd_vel_topic, self.on_cmd_vel, 20)
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 20)
        self.imu_pub = self.create_publisher(Imu, self.imu_topic, 20)
        self.joint_pub = self.create_publisher(JointState, self.joint_states_topic, 20)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.last_cmd_time = self.get_clock().now() - Duration(seconds=3600.0)
        self.last_poll_time = None
        self.last_imu_time = None
        self.last_left_count: Optional[int] = None
        self.last_right_count: Optional[int] = None
        self.last_left_pwm = 0
        self.last_right_pwm = 0
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.imu_yaw = 0.0
        self.left_joint_position = 0.0
        self.right_joint_position = 0.0

        self.arduino = LinuxI2CDevice(self.i2c_bus, self.arduino_address)
        self.imu = LinuxI2CDevice(self.i2c_bus, self.imu_address)
        self._configure_mpu6050()

        self.create_timer(1.0 / self.poll_rate_hz, self.poll_hardware)

        self.get_logger().info(
            "robot_hw_bridge ready on /dev/i2c-%d, arduino=0x%02x, imu=0x%02x, counts/rev=%.3f"
            % (
                self.i2c_bus,
                self.arduino_address,
                self.imu_address,
                self.encoder_counts_per_revolution,
            )
        )

    def destroy_node(self) -> bool:
        try:
            self._send_motor_command(0, 0)
        except Exception:
            pass
        try:
            self.arduino.close()
        except Exception:
            pass
        try:
            self.imu.close()
        except Exception:
            pass
        return super().destroy_node()

    def _configure_mpu6050(self) -> None:
        self._imu_write_reg(0x6B, 0x00)
        self._imu_write_reg(0x19, 0x07)
        self._imu_write_reg(0x1A, 0x03)
        self._imu_write_reg(0x1B, 0x00)
        self._imu_write_reg(0x1C, 0x00)

    def _imu_write_reg(self, register: int, value: int) -> None:
        self.imu.write(bytes((register & 0xFF, value & 0xFF)))

    def _read_mpu6050(self) -> ImuSample:
        payload = self.imu.write_then_read(bytes((0x3B,)), 14)
        ax_raw, ay_raw, az_raw, _temp_raw, gx_raw, gy_raw, gz_raw = struct.unpack(
            ">hhhhhhh", payload
        )
        return ImuSample(
            ax=ax_raw / 16384.0 * GRAVITY,
            ay=ay_raw / 16384.0 * GRAVITY,
            az=az_raw / 16384.0 * GRAVITY,
            gx=math.radians(gx_raw / 131.0),
            gy=math.radians(gy_raw / 131.0),
            gz=math.radians(gz_raw / 131.0),
        )

    def on_cmd_vel(self, msg: Twist) -> None:
        linear = float(msg.linear.x)
        angular = float(msg.angular.z)
        half_sep = self.wheel_separation / 2.0
        left_linear = linear - angular * half_sep
        right_linear = linear + angular * half_sep
        left_pwm = self._linear_speed_to_pwm(left_linear)
        right_pwm = self._linear_speed_to_pwm(right_linear)
        self._send_motor_command(left_pwm, right_pwm)
        self.last_left_pwm = left_pwm
        self.last_right_pwm = right_pwm
        self.last_cmd_time = self.get_clock().now()

    def _linear_speed_to_pwm(self, wheel_linear_speed: float) -> int:
        scaled = 255.0 * wheel_linear_speed / self.max_linear_speed
        return max(-255, min(255, int(round(scaled))))

    def _send_motor_command(self, left_pwm: int, right_pwm: int) -> None:
        payload = struct.pack("<hh", left_pwm, right_pwm)
        try:
            self.arduino.write(payload)
        except OSError as exc:
            self.get_logger().error(f"Failed to write motor command to Arduino: {exc}")

    def poll_hardware(self) -> None:
        now = self.get_clock().now()

        if (now - self.last_cmd_time).nanoseconds > self.cmd_timeout_sec * 1e9:
            if self.last_left_pwm != 0 or self.last_right_pwm != 0:
                self._send_motor_command(0, 0)
                self.last_left_pwm = 0
                self.last_right_pwm = 0

        imu_sample = None
        try:
            imu_sample = self._read_mpu6050()
            self._publish_imu(now, imu_sample)
        except OSError as exc:
            self.get_logger().error(f"Failed to read IMU at 0x{self.imu_address:02x}: {exc}")

        try:
            payload = self.arduino.read(8)
            if len(payload) != 8:
                raise OSError(f"Expected 8 bytes from Arduino, got {len(payload)}")
            left_count, right_count = struct.unpack("<ii", payload)
        except OSError as exc:
            self.get_logger().error(
                f"Failed to read encoders from Arduino at 0x{self.arduino_address:02x}: {exc}"
            )
            return

        if self.last_poll_time is None:
            self.last_poll_time = now
            self.last_left_count = left_count
            self.last_right_count = right_count
            self.left_joint_position = self._counts_to_radians(left_count)
            self.right_joint_position = self._counts_to_radians(right_count)
            return

        dt = (now - self.last_poll_time).nanoseconds / 1e9
        if dt <= 0.0:
            return

        delta_left = left_count - int(self.last_left_count)
        delta_right = right_count - int(self.last_right_count)
        left_distance = self._counts_to_distance(delta_left)
        right_distance = self._counts_to_distance(delta_right)

        prev_theta = self.theta
        wheel_theta = prev_theta + (right_distance - left_distance) / self.wheel_separation
        if self.use_imu_for_odom_heading and imu_sample is not None:
            self.theta = self.imu_yaw
        else:
            self.theta = wheel_theta
        delta_theta = self.theta - prev_theta
        delta_s = 0.5 * (left_distance + right_distance)
        heading = prev_theta + 0.5 * delta_theta
        self.x += delta_s * math.cos(heading)
        self.y += delta_s * math.sin(heading)

        self.left_joint_position = self._counts_to_radians(left_count)
        self.right_joint_position = self._counts_to_radians(right_count)

        linear_velocity = delta_s / dt
        angular_velocity = delta_theta / dt

        self._publish_joint_states(now)
        self._publish_odom(now, linear_velocity, angular_velocity)

        self.last_poll_time = now
        self.last_left_count = left_count
        self.last_right_count = right_count

    def _publish_imu(self, stamp, sample: ImuSample) -> None:
        if self.last_imu_time is not None:
            dt = (stamp - self.last_imu_time).nanoseconds / 1e9
            if dt > 0.0:
                self.imu_yaw += sample.gz * dt
                self.imu_yaw = math.atan2(math.sin(self.imu_yaw), math.cos(self.imu_yaw))
        self.last_imu_time = stamp

        msg = Imu()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.imu_frame
        msg.orientation.w = math.cos(self.imu_yaw / 2.0)
        msg.orientation.z = math.sin(self.imu_yaw / 2.0)
        msg.angular_velocity.x = sample.gx
        msg.angular_velocity.y = sample.gy
        msg.angular_velocity.z = sample.gz
        msg.linear_acceleration.x = sample.ax
        msg.linear_acceleration.y = sample.ay
        msg.linear_acceleration.z = sample.az
        msg.orientation_covariance = [0.05, 0.0, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0, 0.1]
        msg.angular_velocity_covariance = [0.02, 0.0, 0.0, 0.0, 0.02, 0.0, 0.0, 0.0, 0.04]
        msg.linear_acceleration_covariance = [0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.15]
        self.imu_pub.publish(msg)

    def _publish_joint_states(self, stamp) -> None:
        msg = JointState()
        msg.header.stamp = stamp.to_msg()
        msg.name = [self.left_joint_name, self.right_joint_name]
        msg.position = [self.left_joint_position, self.right_joint_position]
        self.joint_pub.publish(msg)

    def _publish_odom(self, stamp, linear_velocity: float, angular_velocity: float) -> None:
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        msg = Odometry()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x = linear_velocity
        msg.twist.twist.angular.z = angular_velocity
        msg.pose.covariance = [
            0.02, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.02, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 99999.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 99999.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 99999.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.05,
        ]
        msg.twist.covariance = [
            0.05, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.05, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 99999.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 99999.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 99999.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.1,
        ]
        self.odom_pub.publish(msg)

        if self.tf_broadcaster is None:
            return

        transform = TransformStamped()
        transform.header.stamp = stamp.to_msg()
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(transform)

    def _counts_to_distance(self, counts: int) -> float:
        revolutions = counts / self.encoder_counts_per_revolution
        return revolutions * 2.0 * math.pi * self.wheel_radius

    def _counts_to_radians(self, counts: int) -> float:
        revolutions = counts / self.encoder_counts_per_revolution
        return revolutions * 2.0 * math.pi


def main() -> None:
    rclpy.init()
    node = RobotHardwareBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
