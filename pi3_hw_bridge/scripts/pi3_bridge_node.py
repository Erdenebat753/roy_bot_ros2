#!/usr/bin/env python3

import ctypes
import errno
import fcntl
import math
import os
import subprocess
import struct
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


I2C_SLAVE = 0x0703
I2C_RDWR = 0x0707
I2C_M_RD = 0x0001
GRAVITY = 9.80665
AUX_PACKET_FORMAT = "<BBHHBB"
AUX_PACKET_SIZE = struct.calcsize(AUX_PACKET_FORMAT)


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class I2CMsg(ctypes.Structure):
    _fields_ = [
        ("addr", ctypes.c_uint16),
        ("flags", ctypes.c_uint16),
        ("len", ctypes.c_uint16),
        ("buf", ctypes.c_void_p),
    ]


class I2CRdwrData(ctypes.Structure):
    _fields_ = [
        ("msgs", ctypes.POINTER(I2CMsg)),
        ("nmsgs", ctypes.c_uint32),
    ]


class I2CDevice:
    def __init__(self, bus: int, address: int) -> None:
        self.address = address
        self.fd = os.open(f"/dev/i2c-{bus}", os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, address)

    def close(self) -> None:
        os.close(self.fd)

    def write(self, payload: bytes) -> None:
        os.write(self.fd, payload)

    def read(self, size: int) -> bytes:
        return os.read(self.fd, size)

    def write_read(self, write_data: bytes, read_size: int) -> bytes:
        write_buf = ctypes.create_string_buffer(write_data, len(write_data))
        read_buf = ctypes.create_string_buffer(read_size)
        msgs = (I2CMsg * 2)()
        msgs[0] = I2CMsg(self.address, 0, len(write_data), ctypes.cast(write_buf, ctypes.c_void_p))
        msgs[1] = I2CMsg(self.address, I2C_M_RD, read_size, ctypes.cast(read_buf, ctypes.c_void_p))
        data = I2CRdwrData(msgs=msgs, nmsgs=2)
        fcntl.ioctl(self.fd, I2C_RDWR, data)
        return read_buf.raw


def read_i2c_bus_name(bus: int) -> str:
    name_path = Path(f"/sys/class/i2c-dev/i2c-{bus}/name")
    try:
        return name_path.read_text(encoding="utf-8").strip()
    except OSError:
        return ""


def discover_i2c_bus(name_contains: str) -> tuple[int, str]:
    hint = name_contains.strip().lower()
    candidates: list[tuple[int, str]] = []

    for name_path in sorted(Path("/sys/class/i2c-dev").glob("i2c-*/name")):
        try:
            name = name_path.read_text(encoding="utf-8").strip()
        except OSError:
            continue

        if hint and hint not in name.lower():
            continue

        try:
            bus = int(name_path.parent.name.split("-", 1)[1])
        except (IndexError, ValueError):
            continue

        candidates.append((bus, name))

    if not candidates:
        suffix = f" containing '{name_contains}'" if name_contains else ""
        raise FileNotFoundError(f"No I2C bus found{suffix}")

    return candidates[0]


class Pi3Bridge(Node):
    def __init__(self) -> None:
        super().__init__("pi3_hw_bridge")

        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("i2c_bus_name_contains", "")
        self.declare_parameter("arduino_address", 0x08)
        self.declare_parameter("imu_address", 0x68)
        self.declare_parameter("poll_rate_hz", 30.0)
        self.declare_parameter("counts_per_rev", 1320.0)
        self.declare_parameter("wheel_radius_m", 0.0335)
        self.declare_parameter("wheel_separation_m", 0.28552678)
        self.declare_parameter("max_linear_speed_mps", 0.35)
        self.declare_parameter("linear_command_scale", 0.60)
        self.declare_parameter("angular_command_scale", 0.68)
        self.declare_parameter("left_pwm_scale", 1.01)
        self.declare_parameter("right_pwm_scale", 0.985)
        self.declare_parameter("left_distance_scale", 1.0)
        self.declare_parameter("right_distance_scale", 1.0)
        self.declare_parameter("imu_yaw_sign", 1.0)
        self.declare_parameter("imu_gyro_z_bias", float("nan"))
        self.declare_parameter("imu_bias_samples", 100)
        self.declare_parameter("imu_gyro_z_deadband", 0.01)
        self.declare_parameter("use_imu_for_odom_heading", False)
        self.declare_parameter("use_imu_yaw_rate_assist", True)
        self.declare_parameter("imu_yaw_rate_blend_gain", 0.20)
        self.declare_parameter("imu_yaw_rate_max_delta_diff_rad", 0.08)
        self.declare_parameter("pwm_send_rate_hz", 12.0)
        self.declare_parameter("pwm_min_delta", 2)
        self.declare_parameter("pwm_accel_per_sec", 180.0)
        self.declare_parameter("pwm_decel_per_sec", 320.0)
        self.declare_parameter("pwm_deadband", 12)
        self.declare_parameter("drive_min_linear_speed_mps", 0.03)
        self.declare_parameter("drive_min_pwm", 40)
        self.declare_parameter("turn_in_place_linear_epsilon", 0.005)
        self.declare_parameter("turn_min_pwm", 56)
        self.declare_parameter("turn_boost_min_angular_speed_radps", 0.12)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("imu_frame", "imu_link")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("enable_aux_sensors", True)
        self.declare_parameter("aux_address", 0x09)
        self.declare_parameter("aux_reconnect_period_sec", 2.0)
        self.declare_parameter("aux_read_retries", 3)
        self.declare_parameter("imu_read_retries", 3)
        self.declare_parameter("bumper_activate_samples", 2)
        self.declare_parameter("bumper_release_samples", 2)
        self.declare_parameter("bumper_left_topic", "/bumper/left_hit")
        self.declare_parameter("bumper_center_topic", "/bumper/center_hit")
        self.declare_parameter("bumper_right_topic", "/bumper/right_hit")
        self.declare_parameter("bumper_scan_topic", "/bumper_front/scan")
        self.declare_parameter("ultrasonic_scan_topic", "/ultrasonic_front/scan")
        self.declare_parameter("battery_topic", "/battery_state")
        self.declare_parameter("led_command_topic", "/led/anim_cmd")
        self.declare_parameter("bumper_frame", "bumper_link")
        self.declare_parameter("ultrasonic_frame", "ultrasonic_link")
        self.declare_parameter("bumper_hit_range_m", 0.17)
        self.declare_parameter("bumper_side_angle_rad", 0.60)
        self.declare_parameter("ultrasonic_min_range_m", 0.03)
        self.declare_parameter("ultrasonic_max_range_m", 2.0)
        self.declare_parameter("battery_min_voltage_v", 10.0)
        self.declare_parameter("battery_max_voltage_v", 17.2)
        self.declare_parameter("battery_percentage_empty_voltage_v", 12.2)
        self.declare_parameter("battery_percentage_full_voltage_v", 16.4)
        self.declare_parameter("battery_charge_connected_voltage_v", 15.8)
        self.declare_parameter("battery_charge_trend_window_sec", 4.0)
        self.declare_parameter("battery_charge_rise_threshold_v", 0.5)
        self.declare_parameter("battery_charge_drop_threshold_v", 0.5)
        self.declare_parameter("battery_invalid_hold_sec", 1.0)
        self.declare_parameter("battery_transition_delta_v", 0.8)
        self.declare_parameter("battery_transition_confirm_samples", 3)
        self.declare_parameter("battery_transition_tolerance_v", 0.25)
        self.declare_parameter("battery_shutdown_voltage_v", 12.2)
        self.declare_parameter("battery_shutdown_confirm_sec", 3.0)
        self.declare_parameter("battery_stale_timeout_sec", 5.0)
        self.declare_parameter("battery_shutdown_enabled", True)
        self.declare_parameter("battery_shutdown_command", "sudo -n /usr/local/bin/pi5-safe-shutdown")

        requested_bus = int(self.get_parameter("i2c_bus").value)
        bus_name_hint = str(self.get_parameter("i2c_bus_name_contains").value).strip()
        if requested_bus >= 0:
            bus = requested_bus
            i2c_bus_name = read_i2c_bus_name(bus)
        else:
            if not bus_name_hint:
                bus_name_hint = "CH341 I2C USB"
            bus, i2c_bus_name = discover_i2c_bus(bus_name_hint)
        self.requested_i2c_bus = requested_bus
        self.i2c_bus_name_hint = bus_name_hint or "CH341 I2C USB"

        self.counts_per_rev = float(self.get_parameter("counts_per_rev").value)
        self.wheel_radius = float(self.get_parameter("wheel_radius_m").value)
        self.wheel_separation = float(self.get_parameter("wheel_separation_m").value)
        self.max_linear_speed = float(self.get_parameter("max_linear_speed_mps").value)
        self.linear_command_scale = float(self.get_parameter("linear_command_scale").value)
        self.angular_command_scale = float(self.get_parameter("angular_command_scale").value)
        self.left_pwm_scale = float(self.get_parameter("left_pwm_scale").value)
        self.right_pwm_scale = float(self.get_parameter("right_pwm_scale").value)
        self.left_distance_scale = float(self.get_parameter("left_distance_scale").value)
        self.right_distance_scale = float(self.get_parameter("right_distance_scale").value)
        self.imu_yaw_sign = float(self.get_parameter("imu_yaw_sign").value)
        self.imu_gyro_z_deadband = float(self.get_parameter("imu_gyro_z_deadband").value)
        self.use_imu_for_odom_heading = bool(
            self.get_parameter("use_imu_for_odom_heading").value
        )
        self.use_imu_yaw_rate_assist = bool(
            self.get_parameter("use_imu_yaw_rate_assist").value
        )
        self.imu_yaw_rate_blend_gain = float(
            self.get_parameter("imu_yaw_rate_blend_gain").value
        )
        self.imu_yaw_rate_max_delta_diff_rad = float(
            self.get_parameter("imu_yaw_rate_max_delta_diff_rad").value
        )
        self.pwm_send_rate_hz = float(self.get_parameter("pwm_send_rate_hz").value)
        self.pwm_min_delta = int(self.get_parameter("pwm_min_delta").value)
        self.pwm_accel_per_sec = float(self.get_parameter("pwm_accel_per_sec").value)
        self.pwm_decel_per_sec = float(self.get_parameter("pwm_decel_per_sec").value)
        self.pwm_deadband = int(self.get_parameter("pwm_deadband").value)
        self.drive_min_linear_speed = float(
            self.get_parameter("drive_min_linear_speed_mps").value
        )
        self.drive_min_pwm = int(self.get_parameter("drive_min_pwm").value)
        self.turn_in_place_linear_epsilon = float(self.get_parameter("turn_in_place_linear_epsilon").value)
        self.turn_min_pwm = int(self.get_parameter("turn_min_pwm").value)
        self.turn_boost_min_angular_speed_radps = float(
            self.get_parameter("turn_boost_min_angular_speed_radps").value
        )
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.imu_frame = str(self.get_parameter("imu_frame").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.enable_aux_sensors = bool(self.get_parameter("enable_aux_sensors").value)
        self.aux_reconnect_period_sec = float(
            self.get_parameter("aux_reconnect_period_sec").value
        )
        self.aux_read_retries = max(1, int(self.get_parameter("aux_read_retries").value))
        self.imu_read_retries = max(1, int(self.get_parameter("imu_read_retries").value))
        self.bumper_activate_samples = max(
            1, int(self.get_parameter("bumper_activate_samples").value)
        )
        self.bumper_release_samples = max(
            1, int(self.get_parameter("bumper_release_samples").value)
        )
        self.bumper_frame = str(self.get_parameter("bumper_frame").value)
        self.ultrasonic_frame = str(self.get_parameter("ultrasonic_frame").value)
        self.bumper_hit_range_m = float(self.get_parameter("bumper_hit_range_m").value)
        self.bumper_side_angle_rad = float(
            self.get_parameter("bumper_side_angle_rad").value
        )
        self.ultrasonic_min_range_m = float(
            self.get_parameter("ultrasonic_min_range_m").value
        )
        self.ultrasonic_max_range_m = float(
            self.get_parameter("ultrasonic_max_range_m").value
        )
        self.battery_min_voltage_v = float(
            self.get_parameter("battery_min_voltage_v").value
        )
        self.battery_max_voltage_v = float(
            self.get_parameter("battery_max_voltage_v").value
        )
        self.battery_percentage_empty_voltage_v = float(
            self.get_parameter("battery_percentage_empty_voltage_v").value
        )
        self.battery_percentage_full_voltage_v = float(
            self.get_parameter("battery_percentage_full_voltage_v").value
        )
        self.battery_charge_connected_voltage_v = float(
            self.get_parameter("battery_charge_connected_voltage_v").value
        )
        self.battery_charge_trend_window_sec = max(
            1.0, float(self.get_parameter("battery_charge_trend_window_sec").value)
        )
        self.battery_charge_rise_threshold_v = max(
            0.01, float(self.get_parameter("battery_charge_rise_threshold_v").value)
        )
        self.battery_charge_drop_threshold_v = max(
            0.01, float(self.get_parameter("battery_charge_drop_threshold_v").value)
        )
        self.battery_invalid_hold_sec = max(
            0.0, float(self.get_parameter("battery_invalid_hold_sec").value)
        )
        self.battery_transition_delta_v = max(
            0.0, float(self.get_parameter("battery_transition_delta_v").value)
        )
        self.battery_transition_confirm_samples = max(
            1, int(self.get_parameter("battery_transition_confirm_samples").value)
        )
        self.battery_transition_tolerance_v = max(
            0.01, float(self.get_parameter("battery_transition_tolerance_v").value)
        )
        self.battery_shutdown_voltage_v = float(
            self.get_parameter("battery_shutdown_voltage_v").value
        )
        self.battery_shutdown_confirm_sec = max(
            0.5, float(self.get_parameter("battery_shutdown_confirm_sec").value)
        )
        self.battery_stale_timeout_sec = max(
            1.0, float(self.get_parameter("battery_stale_timeout_sec").value)
        )
        self.battery_shutdown_enabled = bool(
            self.get_parameter("battery_shutdown_enabled").value
        )
        self.battery_shutdown_command = str(
            self.get_parameter("battery_shutdown_command").value
        ).strip()

        self.i2c_bus = bus
        self.i2c_bus_name = i2c_bus_name
        arduino_addr = int(self.get_parameter("arduino_address").value)
        imu_addr = int(self.get_parameter("imu_address").value)
        aux_addr = int(self.get_parameter("aux_address").value)
        self.arduino_addr = arduino_addr
        self.imu_addr = imu_addr
        self.aux_addr = aux_addr
        bus_label = f"/dev/i2c-{self.i2c_bus}"
        if self.i2c_bus_name:
            self.get_logger().info(f"Using I2C bus {bus_label} ({self.i2c_bus_name})")
        else:
            self.get_logger().info(f"Using I2C bus {bus_label}")
        self.arduino = I2CDevice(bus, arduino_addr)
        self.imu = I2CDevice(bus, imu_addr)
        self.aux = None
        self.last_aux_connect_attempt_ns = None
        self._init_mpu6050()
        configured_bias = float(self.get_parameter("imu_gyro_z_bias").value)
        if math.isnan(configured_bias):
            sample_count = int(self.get_parameter("imu_bias_samples").value)
            self.imu_gyro_z_bias = self._estimate_gyro_z_bias(sample_count)
        else:
            self.imu_gyro_z_bias = configured_bias
        if self.enable_aux_sensors:
            self.connect_aux_device(log_success=False)

        self.cmd_sub = self.create_subscription(
            Twist,
            str(self.get_parameter("cmd_vel_topic").value),
            self.on_cmd_vel,
            10,
        )
        self.odom_pub = self.create_publisher(
            Odometry,
            str(self.get_parameter("odom_topic").value),
            10,
        )
        self.imu_pub = self.create_publisher(
            Imu,
            str(self.get_parameter("imu_topic").value),
            10,
        )
        self.joint_state_pub = self.create_publisher(
            JointState,
            str(self.get_parameter("joint_state_topic").value),
            10,
        )
        self.bumper_left_pub = self.create_publisher(
            Bool,
            str(self.get_parameter("bumper_left_topic").value),
            10,
        )
        self.bumper_center_pub = self.create_publisher(
            Bool,
            str(self.get_parameter("bumper_center_topic").value),
            10,
        )
        self.bumper_right_pub = self.create_publisher(
            Bool,
            str(self.get_parameter("bumper_right_topic").value),
            10,
        )
        self.bumper_scan_pub = self.create_publisher(
            LaserScan,
            str(self.get_parameter("bumper_scan_topic").value),
            10,
        )
        self.ultrasonic_scan_pub = self.create_publisher(
            LaserScan,
            str(self.get_parameter("ultrasonic_scan_topic").value),
            10,
        )
        self.battery_pub = self.create_publisher(
            BatteryState,
            str(self.get_parameter("battery_topic").value),
            10,
        )
        self.led_cmd_sub = self.create_subscription(
            String,
            str(self.get_parameter("led_command_topic").value),
            self.on_led_command,
            10,
        )
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.reset_odom_srv = self.create_service(Trigger, "~/reset_odom", self.on_reset_odom)

        self.last_left_count = None
        self.last_right_count = None
        self.current_left_count = 0
        self.current_right_count = 0
        self.last_time_ns = None
        self.last_imu_time_ns = None
        self.imu_yaw = 0.0
        self.last_imu_angular_velocity_z = 0.0
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.left_pwm = 0
        self.right_pwm = 0
        self.desired_left_pwm = 0
        self.desired_right_pwm = 0
        self.last_sent_left_pwm = None
        self.last_sent_right_pwm = None
        self.last_pwm_send_time_ns = None
        self.bump_left_hit = False
        self.bump_center_hit = False
        self.bump_right_hit = False
        self.raw_bump_left_hit = False
        self.raw_bump_center_hit = False
        self.raw_bump_right_hit = False
        self.bump_left_streak = 0
        self.bump_center_streak = 0
        self.bump_right_streak = 0
        self.ultrasonic_distance_m = float("inf")
        self.battery_voltage_v = float("nan")
        self.battery_percentage = float("nan")
        self.battery_charge_state = "unknown"
        self.battery_trend_filtered_voltage_v = float("nan")
        self.battery_trend_anchor_voltage_v = float("nan")
        self.battery_trend_anchor_ns: int | None = None
        self.last_battery_sample_ns: int | None = None
        self.last_valid_battery_time_ns: int | None = None
        self.battery_transition_candidate_v = float("nan")
        self.battery_transition_candidate_count = 0
        self.battery_transition_candidate_ns: int | None = None
        self.battery_shutdown_pending = False
        self.battery_shutdown_low_since_ns: int | None = None
        self.last_shutdown_attempt_ns: int | None = None
        self.aux_anim_id = 0
        self.aux_brightness = 0

        rate = float(self.get_parameter("poll_rate_hz").value)
        self.poll_rate_hz = rate
        self.create_timer(1.0 / rate, self.poll_once)
        self.get_logger().info(
            f"IMU calibration: yaw_sign={self.imu_yaw_sign:.1f}, gyro_z_bias={self.imu_gyro_z_bias:.6f} rad/s, "
            f"gyro_z_deadband={self.imu_gyro_z_deadband:.6f} rad/s, "
            f"use_imu_for_odom_heading={self.use_imu_for_odom_heading}, "
            f"use_imu_yaw_rate_assist={self.use_imu_yaw_rate_assist}, "
            f"imu_yaw_rate_blend_gain={self.imu_yaw_rate_blend_gain:.2f}, "
            f"imu_yaw_rate_max_delta_diff_rad={self.imu_yaw_rate_max_delta_diff_rad:.3f}, "
            f"pwm_send_rate_hz={self.pwm_send_rate_hz:.1f}, pwm_min_delta={self.pwm_min_delta}, "
            f"pwm_accel_per_sec={self.pwm_accel_per_sec:.1f}, "
            f"pwm_decel_per_sec={self.pwm_decel_per_sec:.1f}, "
            f"pwm_deadband={self.pwm_deadband}, drive_min_pwm={self.drive_min_pwm}, "
            f"turn_min_pwm={self.turn_min_pwm}, "
            f"turn_boost_min_angular_speed_radps={self.turn_boost_min_angular_speed_radps:.2f}, "
            f"aux_enabled={self.enable_aux_sensors}, "
            f"aux_addr=0x{self.aux_addr:02x}, "
            f"bumper_activate_samples={self.bumper_activate_samples}, "
            f"bumper_release_samples={self.bumper_release_samples}, "
            f"battery_range_v=({self.battery_min_voltage_v:.2f}, {self.battery_max_voltage_v:.2f}), "
            f"battery_percent_range_v=({self.battery_percentage_empty_voltage_v:.2f}, {self.battery_percentage_full_voltage_v:.2f}), "
            f"battery_charge_connected_v={self.battery_charge_connected_voltage_v:.2f}, "
            f"battery_charge_trend_window_sec={self.battery_charge_trend_window_sec:.1f}, "
            f"battery_charge_rise_threshold_v={self.battery_charge_rise_threshold_v:.2f}, "
            f"battery_charge_drop_threshold_v={self.battery_charge_drop_threshold_v:.2f}, "
            f"battery_invalid_hold_sec={self.battery_invalid_hold_sec:.1f}, "
            f"battery_transition_delta_v={self.battery_transition_delta_v:.2f}, "
            f"battery_transition_confirm_samples={self.battery_transition_confirm_samples}, "
            f"battery_transition_tolerance_v={self.battery_transition_tolerance_v:.2f}, "
            f"battery_shutdown_v={self.battery_shutdown_voltage_v:.2f}, "
            f"battery_stale_timeout_sec={self.battery_stale_timeout_sec:.1f}"
        )
        self.get_logger().info("pi3 hardware bridge started")

    def destroy_node(self):
        try:
            self.send_pwm(0, 0)
        except Exception:
            pass
        self._close_i2c_device("arduino")
        self._close_i2c_device("imu")
        self._close_i2c_device("aux")
        return super().destroy_node()

    def _close_i2c_device(self, attr_name: str) -> None:
        device = getattr(self, attr_name, None)
        if device is None:
            return
        try:
            device.close()
        except OSError:
            pass
        setattr(self, attr_name, None)

    def _refresh_i2c_bus(self) -> tuple[int, str]:
        if self.requested_i2c_bus >= 0:
            bus = self.requested_i2c_bus
            bus_name = read_i2c_bus_name(bus)
            bus_path = Path(f"/dev/i2c-{bus}")
            if not bus_path.exists():
                raise FileNotFoundError(errno.ENOENT, os.strerror(errno.ENOENT), str(bus_path))
            return bus, bus_name

        return discover_i2c_bus(self.i2c_bus_name_hint)

    def _update_i2c_bus(self, reason: str) -> tuple[int, str]:
        bus, bus_name = self._refresh_i2c_bus()
        if bus != self.i2c_bus or bus_name != self.i2c_bus_name:
            suffix = f" ({bus_name})" if bus_name else ""
            self.get_logger().warn(
                f"I2C bus remapped after {reason}: /dev/i2c-{self.i2c_bus} -> /dev/i2c-{bus}{suffix}"
            )
        self.i2c_bus = bus
        self.i2c_bus_name = bus_name
        return bus, bus_name

    def _open_i2c_device(self, address: int, *, reason: str) -> I2CDevice:
        bus, _bus_name = self._update_i2c_bus(reason)
        return I2CDevice(bus, address)

    def _init_mpu6050(self) -> None:
        self.imu.write(bytes([0x6B, 0x00]))
        self.imu.write(bytes([0x1B, 0x00]))
        self.imu.write(bytes([0x1C, 0x00]))

    def reconnect_imu(self) -> None:
        self._close_i2c_device("imu")
        self.imu = self._open_i2c_device(self.imu_addr, reason="IMU reconnect")
        self._init_mpu6050()

    def read_imu_block(self, register: int, size: int) -> bytes:
        last_exc: OSError | None = None

        for attempt in range(self.imu_read_retries):
            try:
                if self.imu is None:
                    self.reconnect_imu()
                return self.imu.write_read(bytes([register]), size)
            except OSError as exc:
                last_exc = exc
                if attempt + 1 >= self.imu_read_retries:
                    break
                time.sleep(0.002)
                try:
                    self.reconnect_imu()
                except OSError:
                    pass

        raise last_exc or OSError("IMU read failed")

    def _estimate_gyro_z_bias(self, sample_count: int) -> float:
        total = 0.0
        count = 0
        for _ in range(max(1, sample_count)):
            data = self.read_imu_block(0x3B, 14)
            _ax, _ay, _az, _temp, _gx, _gy, gz = struct.unpack(">hhhhhhh", data)
            total += math.radians(gz / 131.0)
            count += 1
            time.sleep(0.005)
        return total / count if count else 0.0

    def connect_aux_device(self, log_success: bool = True) -> bool:
        if not self.enable_aux_sensors:
            return False
        self._close_i2c_device("aux")

        try:
            self.aux = self._open_i2c_device(self.aux_addr, reason="aux reconnect")
            if log_success:
                bus_name_suffix = (
                    f" ({self.i2c_bus_name})" if self.i2c_bus_name else ""
                )
                self.get_logger().info(
                    f"Connected aux sensor MCU on /dev/i2c-{self.i2c_bus}{bus_name_suffix} "
                    f"addr=0x{self.aux_addr:02x}"
                )
            return True
        except OSError as exc:
            self.aux = None
            self.get_logger().warn(
                f"Aux sensor MCU connect failed at 0x{self.aux_addr:02x}: {exc}",
                throttle_duration_sec=5.0,
            )
            return False

    def maybe_reconnect_aux(self, now_ns: int) -> bool:
        if not self.enable_aux_sensors:
            return False
        if self.aux is not None:
            return True
        if self.last_aux_connect_attempt_ns is not None:
            elapsed = (now_ns - self.last_aux_connect_attempt_ns) / 1e9
            if elapsed < self.aux_reconnect_period_sec:
                return False
        self.last_aux_connect_attempt_ns = now_ns
        return self.connect_aux_device()

    def publish_aux_topics(self, now_ns: int) -> None:
        stamp = rclpy.time.Time(nanoseconds=now_ns).to_msg()

        left_msg = Bool()
        left_msg.data = self.bump_left_hit
        self.bumper_left_pub.publish(left_msg)

        center_msg = Bool()
        center_msg.data = self.bump_center_hit
        self.bumper_center_pub.publish(center_msg)

        right_msg = Bool()
        right_msg.data = self.bump_right_hit
        self.bumper_right_pub.publish(right_msg)

        bumper_scan = LaserScan()
        bumper_scan.header.stamp = stamp
        bumper_scan.header.frame_id = self.bumper_frame
        bumper_scan.angle_min = -self.bumper_side_angle_rad
        bumper_scan.angle_max = self.bumper_side_angle_rad
        bumper_scan.angle_increment = self.bumper_side_angle_rad
        bumper_scan.time_increment = 0.0
        bumper_scan.scan_time = 1.0 / max(self.poll_rate_hz, 1.0)
        bumper_scan.range_min = 0.01
        bumper_scan.range_max = max(self.bumper_hit_range_m + 0.05, 0.25)
        bumper_scan.ranges = [
            self.bumper_hit_range_m if self.bump_right_hit else float("inf"),
            self.bumper_hit_range_m if self.bump_center_hit else float("inf"),
            self.bumper_hit_range_m if self.bump_left_hit else float("inf"),
        ]
        bumper_scan.intensities = [
            1.0 if self.bump_right_hit else 0.0,
            1.0 if self.bump_center_hit else 0.0,
            1.0 if self.bump_left_hit else 0.0,
        ]
        self.bumper_scan_pub.publish(bumper_scan)

        ultrasonic_scan = LaserScan()
        ultrasonic_scan.header.stamp = stamp
        ultrasonic_scan.header.frame_id = self.ultrasonic_frame
        ultrasonic_scan.angle_min = -0.12
        ultrasonic_scan.angle_max = 0.12
        ultrasonic_scan.angle_increment = 0.06
        ultrasonic_scan.time_increment = 0.0
        ultrasonic_scan.scan_time = 1.0 / max(self.poll_rate_hz, 1.0)
        ultrasonic_scan.range_min = self.ultrasonic_min_range_m
        ultrasonic_scan.range_max = self.ultrasonic_max_range_m
        ultra_range = (
            self.ultrasonic_distance_m
            if math.isfinite(self.ultrasonic_distance_m)
            else float("inf")
        )
        ultrasonic_scan.ranges = [ultra_range] * 5
        ultrasonic_scan.intensities = [1.0 if math.isfinite(ultra_range) else 0.0] * 5
        self.ultrasonic_scan_pub.publish(ultrasonic_scan)

        battery = BatteryState()
        battery.header.stamp = stamp
        battery.header.frame_id = self.base_frame
        if math.isfinite(self.battery_voltage_v):
            battery.voltage = self.battery_voltage_v
            battery.present = True
            if math.isfinite(self.battery_percentage):
                battery.percentage = self.battery_percentage
            else:
                battery.percentage = float("nan")
            battery.power_supply_status = self.battery_power_supply_status()
            battery.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        else:
            battery.voltage = float("nan")
            battery.present = False
            battery.percentage = float("nan")
            battery.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
            battery.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        self.battery_pub.publish(battery)

    def debounce_bumper_state(
        self,
        raw_value: bool,
        debounced_value: bool,
        last_raw_value: bool,
        streak: int,
    ) -> tuple[bool, bool, int]:
        if raw_value == last_raw_value:
            streak += 1
        else:
            last_raw_value = raw_value
            streak = 1

        if raw_value and not debounced_value and streak >= self.bumper_activate_samples:
            debounced_value = True
        elif (
            not raw_value
            and debounced_value
            and streak >= self.bumper_release_samples
        ):
            debounced_value = False

        return debounced_value, last_raw_value, streak

    def apply_aux_bumper_states(
        self,
        raw_right_hit: bool,
        raw_left_hit: bool,
        raw_center_hit: bool,
    ) -> None:
        self.bump_right_hit, self.raw_bump_right_hit, self.bump_right_streak = (
            self.debounce_bumper_state(
                raw_right_hit,
                self.bump_right_hit,
                self.raw_bump_right_hit,
                self.bump_right_streak,
            )
        )
        self.bump_left_hit, self.raw_bump_left_hit, self.bump_left_streak = (
            self.debounce_bumper_state(
                raw_left_hit,
                self.bump_left_hit,
                self.raw_bump_left_hit,
                self.bump_left_streak,
            )
        )
        self.bump_center_hit, self.raw_bump_center_hit, self.bump_center_streak = (
            self.debounce_bumper_state(
                raw_center_hit,
                self.bump_center_hit,
                self.raw_bump_center_hit,
                self.bump_center_streak,
            )
        )

    def decode_battery_voltage(self, voltage_mv: int) -> float:
        if voltage_mv <= 0:
            return float("nan")

        voltage_v = voltage_mv / 1000.0
        if self.battery_min_voltage_v <= voltage_v <= self.battery_max_voltage_v:
            return voltage_v

        self.get_logger().warn(
            f"Ignoring implausible battery reading: {voltage_v:.3f} V",
            throttle_duration_sec=5.0,
        )
        return float("nan")

    def battery_percentage_from_voltage(self, voltage_v: float) -> float:
        empty_v = self.battery_percentage_empty_voltage_v
        full_v = self.battery_percentage_full_voltage_v
        if not math.isfinite(voltage_v) or full_v <= empty_v:
            return float("nan")
        ratio = (voltage_v - empty_v) / (full_v - empty_v)
        return max(0.0, min(1.0, ratio))

    def battery_power_supply_status(self) -> int:
        if self.battery_charge_state == "charging":
            return BatteryState.POWER_SUPPLY_STATUS_CHARGING
        if self.battery_charge_state == "discharging":
            return BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        if self.battery_charge_state == "full":
            return BatteryState.POWER_SUPPLY_STATUS_FULL
        return BatteryState.POWER_SUPPLY_STATUS_UNKNOWN

    def reset_battery_transition_candidate(self) -> None:
        self.battery_transition_candidate_v = float("nan")
        self.battery_transition_candidate_count = 0
        self.battery_transition_candidate_ns = None

    def accept_battery_voltage(self, voltage_v: float, now_ns: int) -> None:
        self.last_valid_battery_time_ns = now_ns
        self.battery_voltage_v = voltage_v
        self.update_battery_charge_state(voltage_v, now_ns)
        self.battery_percentage = self.battery_percentage_from_voltage(voltage_v)
        self.reset_battery_transition_candidate()

    def clear_battery_voltage(self, now_ns: int) -> None:
        self.battery_voltage_v = float("nan")
        self.battery_percentage = float("nan")
        self.update_battery_charge_state(float("nan"), now_ns)
        self.reset_battery_transition_candidate()

    def apply_battery_voltage_sample(self, voltage_v: float, now_ns: int) -> None:
        if not math.isfinite(voltage_v):
            if (
                math.isfinite(self.battery_voltage_v)
                and self.last_valid_battery_time_ns is not None
                and (now_ns - self.last_valid_battery_time_ns) / 1e9 <= self.battery_invalid_hold_sec
            ):
                return
            self.clear_battery_voltage(now_ns)
            return

        current_voltage_v = self.battery_voltage_v
        if (
            math.isfinite(current_voltage_v)
            and abs(voltage_v - current_voltage_v) >= self.battery_transition_delta_v
        ):
            candidate_voltage_v = self.battery_transition_candidate_v
            if (
                math.isfinite(candidate_voltage_v)
                and abs(voltage_v - candidate_voltage_v) <= self.battery_transition_tolerance_v
            ):
                next_count = self.battery_transition_candidate_count + 1
                self.battery_transition_candidate_v = (
                    candidate_voltage_v * self.battery_transition_candidate_count + voltage_v
                ) / next_count
                self.battery_transition_candidate_count = next_count
            else:
                self.battery_transition_candidate_v = voltage_v
                self.battery_transition_candidate_count = 1
                self.battery_transition_candidate_ns = now_ns

            if self.battery_transition_candidate_count < self.battery_transition_confirm_samples:
                return

            voltage_v = self.battery_transition_candidate_v

        self.accept_battery_voltage(voltage_v, now_ns)

    def update_battery_charge_state(self, voltage_v: float, now_ns: int) -> None:
        if not math.isfinite(voltage_v):
            self.battery_charge_state = "unknown"
            self.battery_trend_filtered_voltage_v = float("nan")
            self.battery_trend_anchor_voltage_v = float("nan")
            self.battery_trend_anchor_ns = None
            self.last_battery_sample_ns = None
            return

        previous_sample_ns = self.last_battery_sample_ns
        self.last_battery_sample_ns = now_ns
        if previous_sample_ns is None:
            self.battery_trend_filtered_voltage_v = voltage_v
            self.battery_trend_anchor_voltage_v = voltage_v
            self.battery_trend_anchor_ns = now_ns
            if voltage_v >= self.battery_charge_connected_voltage_v:
                self.battery_charge_state = "charging"
            return

        dt = max(
            (now_ns - previous_sample_ns) / 1e9,
            1.0 / max(self.poll_rate_hz, 1.0),
        )
        alpha = min(1.0, dt / self.battery_charge_trend_window_sec)
        if not math.isfinite(self.battery_trend_filtered_voltage_v):
            self.battery_trend_filtered_voltage_v = voltage_v
        else:
            self.battery_trend_filtered_voltage_v += (
                voltage_v - self.battery_trend_filtered_voltage_v
            ) * alpha

        if not math.isfinite(self.battery_trend_anchor_voltage_v) or self.battery_trend_anchor_ns is None:
            self.battery_trend_anchor_voltage_v = self.battery_trend_filtered_voltage_v
            self.battery_trend_anchor_ns = now_ns
            return

        elapsed_sec = (now_ns - self.battery_trend_anchor_ns) / 1e9
        if elapsed_sec < self.battery_charge_trend_window_sec:
            if (
                self.battery_charge_state == "unknown"
                and self.battery_trend_filtered_voltage_v >= self.battery_charge_connected_voltage_v
            ):
                self.battery_charge_state = "charging"
            return

        delta_v = self.battery_trend_filtered_voltage_v - self.battery_trend_anchor_voltage_v
        if delta_v >= self.battery_charge_rise_threshold_v:
            self.battery_charge_state = "charging"
        elif delta_v <= -self.battery_charge_drop_threshold_v:
            self.battery_charge_state = "discharging"
        elif (
            self.battery_trend_filtered_voltage_v >= self.battery_percentage_full_voltage_v - 0.03
            and self.battery_charge_state == "charging"
        ):
            self.battery_charge_state = "full"
        elif self.battery_charge_state == "unknown":
            if self.battery_trend_filtered_voltage_v >= self.battery_charge_connected_voltage_v:
                self.battery_charge_state = "charging"
            else:
                self.battery_charge_state = "discharging"

        self.battery_trend_anchor_voltage_v = self.battery_trend_filtered_voltage_v
        self.battery_trend_anchor_ns = now_ns

    def maybe_trigger_shutdown(self, now_ns: int) -> None:
        if not self.battery_shutdown_enabled or self.battery_shutdown_pending:
            return
        if not self.battery_shutdown_command:
            return
        if self.last_shutdown_attempt_ns is not None:
            elapsed = (now_ns - self.last_shutdown_attempt_ns) / 1e9
            if elapsed < 30.0:
                return
        self.last_shutdown_attempt_ns = now_ns
        self.battery_shutdown_pending = True
        self.get_logger().warn(
            f"Battery below shutdown threshold ({self.battery_shutdown_voltage_v:.2f} V); requesting Pi shutdown",
            throttle_duration_sec=30.0,
        )
        try:
            self.send_pwm(0, 0)
        except OSError as exc:
            self.get_logger().warn(
                f"Failed to send final stop PWM before shutdown: {exc}",
                throttle_duration_sec=30.0,
            )
        try:
            subprocess.Popen(
                ["/usr/bin/bash", "-lc", self.battery_shutdown_command],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            self.get_logger().warn(
                f"Executing battery shutdown command: {self.battery_shutdown_command}",
                throttle_duration_sec=30.0,
            )
        except Exception as exc:
            self.battery_shutdown_pending = False
            self.get_logger().error(f"Battery shutdown command failed: {exc}")

    def update_battery_safety(self, now_ns: int) -> None:
        battery_is_stale = (
            self.last_valid_battery_time_ns is None
            or (now_ns - self.last_valid_battery_time_ns) / 1e9 > self.battery_stale_timeout_sec
        )

        if battery_is_stale:
            self.battery_shutdown_low_since_ns = None
            self.get_logger().warn(
                (
                    f"Battery telemetry stale for more than {self.battery_stale_timeout_sec:.1f}s; "
                    "continuing motion commands and waiting for telemetry recovery"
                ),
                throttle_duration_sec=5.0,
            )
            return

        voltage_v = self.battery_voltage_v
        if math.isfinite(voltage_v):
            if voltage_v <= self.battery_shutdown_voltage_v:
                if self.battery_shutdown_low_since_ns is None:
                    self.battery_shutdown_low_since_ns = now_ns
                elif (
                    (now_ns - self.battery_shutdown_low_since_ns) / 1e9
                    >= self.battery_shutdown_confirm_sec
                ):
                    self.maybe_trigger_shutdown(now_ns)
            else:
                self.battery_shutdown_low_since_ns = None
            return

        self.battery_shutdown_low_since_ns = None
        self.get_logger().warn(
            "Battery reading invalid; continuing motion commands until telemetry recovers",
            throttle_duration_sec=5.0,
        )

    def read_aux_status(self, now_ns: int) -> None:
        if not self.enable_aux_sensors:
            return
        if not self.maybe_reconnect_aux(now_ns):
            return
        parsed_packet = None
        last_exc: OSError | None = None

        for attempt in range(self.aux_read_retries):
            try:
                raw = self.aux.read(AUX_PACKET_SIZE)
                if len(raw) != AUX_PACKET_SIZE:
                    raise OSError(f"Expected {AUX_PACKET_SIZE} aux bytes, got {len(raw)}")
                packet = struct.unpack(AUX_PACKET_FORMAT, raw)
                if packet[0] != 0xAA:
                    raise OSError(f"Unexpected aux packet header 0x{packet[0]:02x}")
                parsed_packet = packet
                break
            except OSError as exc:
                last_exc = exc
                if attempt + 1 < self.aux_read_retries:
                    time.sleep(0.002)
                    continue

        if parsed_packet is None:
            self.get_logger().warn(
                f"Aux sensor read failed: {last_exc}",
                throttle_duration_sec=5.0,
            )
            try:
                self.aux.close()
            except OSError:
                pass
            self.aux = None
            return

        _header, flags, distance_cm, voltage_mv, anim_id, brightness = parsed_packet

        self.apply_aux_bumper_states(
            raw_right_hit=bool(flags & 0x01),
            raw_left_hit=bool(flags & 0x02),
            raw_center_hit=bool(flags & 0x04),
        )
        self.ultrasonic_distance_m = (
            float("inf")
            if distance_cm == 0
            else max(self.ultrasonic_min_range_m, min(self.ultrasonic_max_range_m, distance_cm / 100.0))
        )
        decoded_voltage = self.decode_battery_voltage(voltage_mv)
        self.apply_battery_voltage_sample(decoded_voltage, now_ns)
        self.aux_anim_id = anim_id
        self.aux_brightness = brightness
        self.publish_aux_topics(now_ns)

    def on_led_command(self, msg: String) -> None:
        if not self.enable_aux_sensors:
            return
        payload = msg.data.strip().encode("ascii", errors="ignore")[:39]
        if not payload:
            return
        now_ns = self.get_clock().now().nanoseconds
        if not self.maybe_reconnect_aux(now_ns):
            return
        try:
            self.aux.write(payload)
        except OSError as exc:
            self.get_logger().warn(f"LED command write failed: {exc}", throttle_duration_sec=2.0)
            try:
                self.aux.close()
            except OSError:
                pass
            self.aux = None

    def on_cmd_vel(self, msg: Twist) -> None:
        raw_v = float(msg.linear.x)
        raw_w = float(msg.angular.z)
        v = raw_v * self.linear_command_scale
        w = raw_w * self.angular_command_scale
        half = self.wheel_separation * 0.5
        left_speed = v - w * half
        right_speed = v + w * half
        left_pwm = self.speed_to_pwm(left_speed, self.left_pwm_scale)
        right_pwm = self.speed_to_pwm(right_speed, self.right_pwm_scale)

        # Small forward commands can fall below motor breakaway torque.
        if abs(v) >= self.drive_min_linear_speed:
            left_pwm = self.apply_min_drive_pwm(left_pwm)
            right_pwm = self.apply_min_drive_pwm(right_pwm)

        # In-place turns need extra breakaway torque to overcome static friction.
        if (
            abs(v) < self.turn_in_place_linear_epsilon
            and abs(raw_w) >= self.turn_boost_min_angular_speed_radps
        ):
            left_pwm = self.apply_min_turn_pwm(left_pwm)
            right_pwm = self.apply_min_turn_pwm(right_pwm)

        self.desired_left_pwm = left_pwm
        self.desired_right_pwm = right_pwm

    def speed_to_pwm(self, wheel_speed: float, motor_scale: float) -> int:
        value = round(255.0 * wheel_speed / self.max_linear_speed * motor_scale)
        value = max(-255, min(255, int(value)))
        if abs(value) < self.pwm_deadband:
            return 0
        return value

    def send_pwm(self, left_pwm: int, right_pwm: int) -> None:
        if self.arduino is None:
            raise OSError(errno.ENODEV, "Arduino I2C device is not connected")
        self.arduino.write(struct.pack("<hh", left_pwm, right_pwm))

    def blend_yaw_delta(self, wheel_delta: float, imu_delta: float) -> float:
        diff = normalize_angle(imu_delta - wheel_delta)
        if abs(diff) > self.imu_yaw_rate_max_delta_diff_rad:
            return wheel_delta

        gain = max(0.0, min(1.0, self.imu_yaw_rate_blend_gain))
        return (1.0 - gain) * wheel_delta + gain * imu_delta

    def reconnect_arduino(self) -> None:
        self._close_i2c_device("arduino")
        self.arduino = self._open_i2c_device(self.arduino_addr, reason="Arduino reconnect")

    def maybe_send_pwm(self, now_ns: int) -> None:
        send_interval = 1.0 / max(self.pwm_send_rate_hz, 1.0)
        if self.last_pwm_send_time_ns is not None:
            dt = (now_ns - self.last_pwm_send_time_ns) / 1e9
        else:
            dt = send_interval

        next_left_pwm = self.ramp_pwm(self.left_pwm, self.desired_left_pwm, dt)
        next_right_pwm = self.ramp_pwm(self.right_pwm, self.desired_right_pwm, dt)

        target_changed = (
            self.last_sent_left_pwm is None
            or self.last_sent_right_pwm is None
            or abs(next_left_pwm - self.last_sent_left_pwm) >= self.pwm_min_delta
            or abs(next_right_pwm - self.last_sent_right_pwm) >= self.pwm_min_delta
        )
        nonzero_keepalive = next_left_pwm != 0 or next_right_pwm != 0
        needs_stop_refresh = (
            next_left_pwm == 0
            and next_right_pwm == 0
            and (self.last_sent_left_pwm != 0 or self.last_sent_right_pwm != 0)
        )
        should_send = False
        if target_changed or needs_stop_refresh:
            should_send = dt >= send_interval
        elif nonzero_keepalive:
            should_send = dt >= send_interval

        if not should_send:
            return

        try:
            self.send_pwm(next_left_pwm, next_right_pwm)
            self.left_pwm = next_left_pwm
            self.right_pwm = next_right_pwm
            self.last_sent_left_pwm = next_left_pwm
            self.last_sent_right_pwm = next_right_pwm
            self.last_pwm_send_time_ns = now_ns
        except OSError as exc:
            self.get_logger().warn(f"PWM write failed: {exc}", throttle_duration_sec=2.0)
            self.left_pwm = 0
            self.right_pwm = 0
            self.last_sent_left_pwm = None
            self.last_sent_right_pwm = None
            self.last_pwm_send_time_ns = now_ns
            try:
                self.reconnect_arduino()
            except OSError as reconnect_exc:
                self.get_logger().warn(f"Arduino reconnect failed: {reconnect_exc}", throttle_duration_sec=5.0)

    def poll_once(self) -> None:
        now_ns = self.get_clock().now().nanoseconds

        self.maybe_send_pwm(now_ns)
        self.read_aux_status(now_ns)
        self.update_battery_safety(now_ns)

        imu_ok = False
        try:
            imu_msg = self.read_imu(now_ns)
            self.imu_pub.publish(imu_msg)
            imu_ok = True
        except OSError as exc:
            self.get_logger().warn(f"IMU read failed: {exc}", throttle_duration_sec=5.0)

        try:
            if self.arduino is None:
                self.reconnect_arduino()
            raw = self.arduino.read(8)
            left_count, right_count = struct.unpack("<ii", raw)
            self.current_left_count = left_count
            self.current_right_count = right_count
        except OSError as exc:
            self.get_logger().warn(f"Encoder read failed: {exc}", throttle_duration_sec=5.0)
            try:
                self.reconnect_arduino()
            except OSError as reconnect_exc:
                self.get_logger().warn(
                    f"Arduino reconnect failed after encoder read error: {reconnect_exc}",
                    throttle_duration_sec=5.0,
                )
            self.publish_joint_states(now_ns, self.current_left_count, self.current_right_count)
            return

        self.publish_joint_states(now_ns, self.current_left_count, self.current_right_count)

        if self.last_left_count is None:
            self.last_left_count = left_count
            self.last_right_count = right_count
            self.last_time_ns = now_ns
            return

        dt = (now_ns - self.last_time_ns) / 1e9
        if dt <= 0.0:
            return

        d_left = left_count - self.last_left_count
        d_right = right_count - self.last_right_count
        left_dist = self.counts_to_distance(d_left, self.left_distance_scale)
        right_dist = self.counts_to_distance(d_right, self.right_distance_scale)
        center_dist = 0.5 * (left_dist + right_dist)
        d_theta = (right_dist - left_dist) / self.wheel_separation
        imu_delta = self.last_imu_angular_velocity_z * dt if imu_ok else None

        prev_theta = self.theta
        if self.use_imu_for_odom_heading and imu_ok:
            self.theta = normalize_angle(self.imu_yaw)
            d_theta_used = normalize_angle(self.theta - prev_theta)
        else:
            d_theta_used = d_theta
            if self.use_imu_yaw_rate_assist and imu_delta is not None:
                d_theta_used = self.blend_yaw_delta(d_theta, imu_delta)
            self.theta = normalize_angle(prev_theta + d_theta_used)
        heading = prev_theta + 0.5 * d_theta_used
        self.x += center_dist * math.cos(heading)
        self.y += center_dist * math.sin(heading)

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.theta * 0.5)
        odom.pose.pose.orientation.w = math.cos(self.theta * 0.5)
        odom.twist.twist.linear.x = center_dist / dt
        odom.twist.twist.angular.z = d_theta_used / dt
        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = odom.child_frame_id
            tf.transform.translation.x = self.x
            tf.transform.translation.y = self.y
            tf.transform.rotation = odom.pose.pose.orientation
            self.tf_broadcaster.sendTransform(tf)

        self.last_left_count = left_count
        self.last_right_count = right_count
        self.last_time_ns = now_ns

    def on_reset_odom(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        now_ns = self.get_clock().now().nanoseconds
        try:
            raw = self.arduino.read(8)
            left_count, right_count = struct.unpack("<ii", raw)
            self.current_left_count = left_count
            self.current_right_count = right_count
        except OSError as exc:
            response.success = False
            response.message = f"Encoder read failed during odom reset: {exc}"
            return response

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.imu_yaw = 0.0
        self.last_imu_angular_velocity_z = 0.0
        self.last_left_count = self.current_left_count
        self.last_right_count = self.current_right_count
        self.last_time_ns = now_ns
        self.last_imu_time_ns = now_ns

        response.success = True
        response.message = (
            f"Odom reset to zero at encoder counts "
            f"L={self.current_left_count} R={self.current_right_count}"
        )
        self.get_logger().info(response.message)
        return response

    def read_imu(self, now_ns: int) -> Imu:
        data = self.read_imu_block(0x3B, 14)
        ax, ay, az, _temp, gx, gy, gz = struct.unpack(">hhhhhhh", data)
        raw_gz = math.radians(gz / 131.0)
        corrected_gz = self.imu_yaw_sign * (raw_gz - self.imu_gyro_z_bias)
        if abs(corrected_gz) < self.imu_gyro_z_deadband:
            corrected_gz = 0.0

        if self.last_imu_time_ns is not None:
            dt = (now_ns - self.last_imu_time_ns) / 1e9
            if dt > 0.0:
                self.imu_yaw = normalize_angle(self.imu_yaw + corrected_gz * dt)
        self.last_imu_time_ns = now_ns
        self.last_imu_angular_velocity_z = corrected_gz

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.imu_frame
        msg.orientation.z = math.sin(self.imu_yaw * 0.5)
        msg.orientation.w = math.cos(self.imu_yaw * 0.5)
        msg.angular_velocity.x = math.radians(gx / 131.0)
        msg.angular_velocity.y = math.radians(gy / 131.0)
        msg.angular_velocity.z = corrected_gz
        msg.linear_acceleration.x = ax / 16384.0 * GRAVITY
        msg.linear_acceleration.y = ay / 16384.0 * GRAVITY
        msg.linear_acceleration.z = az / 16384.0 * GRAVITY
        return msg

    def counts_to_distance(self, counts: int, distance_scale: float) -> float:
        return counts / self.counts_per_rev * (2.0 * math.pi * self.wheel_radius) * distance_scale

    def ramp_pwm(self, current_pwm: int, target_pwm: int, dt: float) -> int:
        if current_pwm == target_pwm:
            return target_pwm

        accel_step = max(1, int(round(max(0.0, self.pwm_accel_per_sec) * dt)))
        decel_step = max(1, int(round(max(0.0, self.pwm_decel_per_sec) * dt)))
        current = int(current_pwm)
        target = int(target_pwm)

        if current != 0 and target != 0 and (current > 0) != (target > 0):
            if abs(current) <= decel_step:
                current = 0
            else:
                return current - int(math.copysign(decel_step, current))

        step = accel_step if abs(target) > abs(current) else decel_step
        delta = target - current
        if abs(delta) <= step:
            return target
        return current + int(math.copysign(step, delta))

    def apply_min_turn_pwm(self, pwm: int) -> int:
        if pwm == 0:
            return 0
        if 0 < pwm < self.turn_min_pwm:
            return self.turn_min_pwm
        if -self.turn_min_pwm < pwm < 0:
            return -self.turn_min_pwm
        return pwm

    def apply_min_drive_pwm(self, pwm: int) -> int:
        if pwm == 0:
            return 0
        if 0 < pwm < self.drive_min_pwm:
            return self.drive_min_pwm
        if -self.drive_min_pwm < pwm < 0:
            return -self.drive_min_pwm
        return pwm

    def publish_joint_states(self, now_ns: int, left_count: int, right_count: int) -> None:
        msg = JointState()
        msg.header.stamp = rclpy.time.Time(nanoseconds=now_ns).to_msg()
        msg.name = ["left_wheel_joint", "right_wheel_joint"]
        msg.position = [
            (left_count / self.counts_per_rev) * (2.0 * math.pi),
            (right_count / self.counts_per_rev) * (2.0 * math.pi),
        ]
        self.joint_state_pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = Pi3Bridge()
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
