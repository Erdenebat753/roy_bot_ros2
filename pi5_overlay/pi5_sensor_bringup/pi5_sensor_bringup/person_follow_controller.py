#!/usr/bin/env python3

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, String


def _zero_twist() -> Twist:
    return Twist()


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


class PersonFollowController(Node):
    def __init__(self) -> None:
        super().__init__("person_follow_controller")

        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("pointcloud_topic", "/camera/depth/obstacles")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("bumper_left_topic", "/bumper/left_hit")
        self.declare_parameter("bumper_center_topic", "/bumper/center_hit")
        self.declare_parameter("bumper_right_topic", "/bumper/right_hit")
        self.declare_parameter("status_topic", "/follow_person/status")
        self.declare_parameter("target_visible_topic", "/follow_person/target_visible")
        self.declare_parameter("status_path", "/tmp/pi5_person_follow_status.json")
        self.declare_parameter("publish_rate_hz", 10.0)
        self.declare_parameter("cloud_timeout_sec", 1.5)
        self.declare_parameter("scan_timeout_sec", 1.0)
        self.declare_parameter("lost_timeout_sec", 1.0)
        self.declare_parameter("target_memory_sec", 1.2)
        self.declare_parameter("reacquire_timeout_sec", 2.0)
        self.declare_parameter("status_write_interval_sec", 0.25)
        self.declare_parameter("foreground_depth_window_m", 0.55)

        self.declare_parameter("target_min_range_m", 0.55)
        self.declare_parameter("target_max_range_m", 3.00)
        self.declare_parameter("target_desired_distance_m", 1.05)
        self.declare_parameter("distance_deadband_m", 0.08)
        self.declare_parameter("bearing_deadband_rad", 0.18)
        self.declare_parameter("max_abs_x_m", 0.85)
        self.declare_parameter("min_y_m", -0.25)
        self.declare_parameter("max_y_m", 0.45)
        self.declare_parameter("row_stride", 1)
        self.declare_parameter("col_stride", 1)
        self.declare_parameter("cluster_gap_m", 0.18)
        self.declare_parameter("min_cluster_points", 4)
        self.declare_parameter("max_cluster_width_m", 0.95)
        self.declare_parameter("target_smoothing_alpha", 0.22)
        self.declare_parameter("acquire_max_abs_bearing_rad", 0.22)
        self.declare_parameter("acquire_max_distance_m", 2.20)
        self.declare_parameter("acquire_min_width_m", 0.08)
        self.declare_parameter("acquire_max_width_m", 0.75)
        self.declare_parameter("acquire_min_points", 12)
        self.declare_parameter("target_max_width_for_motion_m", 0.80)

        self.declare_parameter("linear_kp", 0.65)
        self.declare_parameter("angular_kp", 0.80)
        self.declare_parameter("max_linear_speed_mps", 0.16)
        self.declare_parameter("max_angular_speed_radps", 0.32)
        self.declare_parameter("turn_only_bearing_rad", 0.28)
        self.declare_parameter("align_stop_bearing_rad", 0.22)
        self.declare_parameter("bearing_slowdown_rad", 0.35)
        self.declare_parameter("bearing_reverse_guard_rad", 0.28)
        self.declare_parameter("command_smoothing_alpha", 0.18)
        self.declare_parameter("reacquire_angular_speed_radps", 0.16)
        self.declare_parameter("angular_velocity_damping_gain", 0.30)
        self.declare_parameter("angular_velocity_deadband_radps", 0.03)

        self.declare_parameter("scan_emergency_stop_distance_m", 0.20)
        self.declare_parameter("scan_sector_half_angle_deg", 10.0)

        self.cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.pointcloud_topic = str(self.get_parameter("pointcloud_topic").value)
        self.scan_topic = str(self.get_parameter("scan_topic").value)
        self.status_topic = str(self.get_parameter("status_topic").value)
        self.target_visible_topic = str(self.get_parameter("target_visible_topic").value)
        self.status_path = Path(str(self.get_parameter("status_path").value))

        self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.cloud_timeout_sec = float(self.get_parameter("cloud_timeout_sec").value)
        self.scan_timeout_sec = float(self.get_parameter("scan_timeout_sec").value)
        self.lost_timeout_sec = float(self.get_parameter("lost_timeout_sec").value)
        self.target_memory_sec = float(self.get_parameter("target_memory_sec").value)
        self.reacquire_timeout_sec = max(
            self.lost_timeout_sec,
            float(self.get_parameter("reacquire_timeout_sec").value),
        )
        self.status_write_interval_sec = float(self.get_parameter("status_write_interval_sec").value)
        self.foreground_depth_window_m = max(
            0.10,
            float(self.get_parameter("foreground_depth_window_m").value),
        )

        self.target_min_range_m = float(self.get_parameter("target_min_range_m").value)
        self.target_max_range_m = float(self.get_parameter("target_max_range_m").value)
        self.target_desired_distance_m = float(
            self.get_parameter("target_desired_distance_m").value
        )
        self.distance_deadband_m = float(self.get_parameter("distance_deadband_m").value)
        self.bearing_deadband_rad = float(self.get_parameter("bearing_deadband_rad").value)
        self.max_abs_x_m = float(self.get_parameter("max_abs_x_m").value)
        self.min_y_m = float(self.get_parameter("min_y_m").value)
        self.max_y_m = float(self.get_parameter("max_y_m").value)
        self.row_stride = max(1, int(self.get_parameter("row_stride").value))
        self.col_stride = max(1, int(self.get_parameter("col_stride").value))
        self.cluster_gap_m = float(self.get_parameter("cluster_gap_m").value)
        self.min_cluster_points = max(1, int(self.get_parameter("min_cluster_points").value))
        self.max_cluster_width_m = float(self.get_parameter("max_cluster_width_m").value)
        self.target_smoothing_alpha = _clamp(
            float(self.get_parameter("target_smoothing_alpha").value),
            0.05,
            0.95,
        )
        self.acquire_max_abs_bearing_rad = float(
            self.get_parameter("acquire_max_abs_bearing_rad").value
        )
        self.acquire_max_distance_m = float(self.get_parameter("acquire_max_distance_m").value)
        self.acquire_min_width_m = float(self.get_parameter("acquire_min_width_m").value)
        self.acquire_max_width_m = float(self.get_parameter("acquire_max_width_m").value)
        self.acquire_min_points = max(1, int(self.get_parameter("acquire_min_points").value))
        self.target_max_width_for_motion_m = float(
            self.get_parameter("target_max_width_for_motion_m").value
        )

        self.linear_kp = float(self.get_parameter("linear_kp").value)
        self.angular_kp = float(self.get_parameter("angular_kp").value)
        self.max_linear_speed_mps = float(self.get_parameter("max_linear_speed_mps").value)
        self.max_angular_speed_radps = float(
            self.get_parameter("max_angular_speed_radps").value
        )
        self.turn_only_bearing_rad = float(self.get_parameter("turn_only_bearing_rad").value)
        self.align_stop_bearing_rad = float(self.get_parameter("align_stop_bearing_rad").value)
        self.bearing_slowdown_rad = max(
            self.align_stop_bearing_rad,
            float(self.get_parameter("bearing_slowdown_rad").value),
        )
        self.bearing_reverse_guard_rad = max(
            self.bearing_deadband_rad,
            float(self.get_parameter("bearing_reverse_guard_rad").value),
        )
        self.command_smoothing_alpha = _clamp(
            float(self.get_parameter("command_smoothing_alpha").value),
            0.05,
            1.0,
        )
        self.reacquire_angular_speed_radps = _clamp(
            float(self.get_parameter("reacquire_angular_speed_radps").value),
            0.05,
            self.max_angular_speed_radps,
        )
        self.angular_velocity_damping_gain = _clamp(
            float(self.get_parameter("angular_velocity_damping_gain").value),
            0.0,
            2.0,
        )
        self.angular_velocity_deadband_radps = max(
            0.0,
            float(self.get_parameter("angular_velocity_deadband_radps").value),
        )

        self.scan_emergency_stop_distance_m = float(
            self.get_parameter("scan_emergency_stop_distance_m").value
        )
        self.scan_sector_half_angle_deg = float(
            self.get_parameter("scan_sector_half_angle_deg").value
        )

        self.cmd_publisher = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.status_publisher = self.create_publisher(String, self.status_topic, 10)
        self.target_visible_publisher = self.create_publisher(Bool, self.target_visible_topic, 10)

        self.create_subscription(
            PointCloud2,
            self.pointcloud_topic,
            self._on_pointcloud,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            self.odom_topic,
            self._on_odom,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            LaserScan,
            self.scan_topic,
            self._on_scan,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter("bumper_left_topic").value),
            self._on_bumper_left,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter("bumper_center_topic").value),
            self._on_bumper_center,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter("bumper_right_topic").value),
            self._on_bumper_right,
            10,
        )

        self.latest_target: dict[str, Any] | None = None
        self.last_target_seen_ns: int | None = None
        self.last_cloud_ns: int | None = None
        self.front_scan_distance_m: float | None = None
        self.last_scan_ns: int | None = None
        self.bump_left_hit = False
        self.bump_center_hit = False
        self.bump_right_hit = False
        self.last_status_write_ns = 0
        self.last_status_text = ""
        self.last_state = "starting"
        self.last_command = _zero_twist()
        self.filtered_bearing: float | None = None
        self.last_turn_bearing_sign = 0
        self.current_angular_velocity_z = 0.0
        self.last_sampled_point_count = 0
        self.last_filtered_point_count = 0
        self.last_cluster_candidate_count = 0
        self.last_selected_cluster_width_m: float | None = None
        self.last_foreground_point_count = 0
        self.last_nearest_depth_m: float | None = None

        timer_period = 1.0 / max(self.publish_rate_hz, 1.0)
        self.create_timer(timer_period, self._on_control_timer)

        self.get_logger().info(
            "person follow controller started "
            f"(cmd_vel={self.cmd_vel_topic}, odom={self.odom_topic}, "
            f"cloud={self.pointcloud_topic}, scan={self.scan_topic})"
        )
        self._publish_status("starting", command=_zero_twist())

    def _now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def _any_bumper_hit(self) -> bool:
        return self.bump_left_hit or self.bump_center_hit or self.bump_right_hit

    def _on_bumper_left(self, msg: Bool) -> None:
        self.bump_left_hit = bool(msg.data)

    def _on_bumper_center(self, msg: Bool) -> None:
        self.bump_center_hit = bool(msg.data)

    def _on_bumper_right(self, msg: Bool) -> None:
        self.bump_right_hit = bool(msg.data)

    def _on_scan(self, msg: LaserScan) -> None:
        self.last_scan_ns = self._now_ns()
        if not msg.ranges:
            self.front_scan_distance_m = None
            return

        half_angle = math.radians(self.scan_sector_half_angle_deg)
        start_angle = -half_angle
        end_angle = half_angle
        angle_min = msg.angle_min
        angle_increment = msg.angle_increment if abs(msg.angle_increment) > 1e-9 else 1.0

        start_index = max(0, int((start_angle - angle_min) / angle_increment))
        end_index = min(len(msg.ranges) - 1, int((end_angle - angle_min) / angle_increment))
        if end_index < start_index:
            self.front_scan_distance_m = None
            return

        values = []
        for value in msg.ranges[start_index : end_index + 1]:
            if math.isfinite(value) and value > 0.0:
                values.append(float(value))
        self.front_scan_distance_m = min(values) if values else None

    def _on_odom(self, msg: Odometry) -> None:
        self.current_angular_velocity_z = float(msg.twist.twist.angular.z)

    def _on_pointcloud(self, msg: PointCloud2) -> None:
        try:
            points = point_cloud2.read_points_numpy(
                msg,
                field_names=["x", "y", "z"],
                skip_nans=False,
                reshape_organized_cloud=True,
            )
        except Exception:
            points = point_cloud2.read_points_numpy(
                msg,
                field_names=["x", "y", "z"],
                skip_nans=False,
            )

        if points.ndim == 3:
            sampled = points[:: self.row_stride, :: self.col_stride, :]
        else:
            step = max(self.row_stride, self.col_stride)
            sampled = points[::step]

        xyz = sampled.reshape(-1, 3).astype(np.float32, copy=False)
        self.last_sampled_point_count = int(xyz.shape[0])
        if xyz.size == 0:
            self.last_filtered_point_count = 0
            self.last_cluster_candidate_count = 0
            self.last_selected_cluster_width_m = None
            self.last_foreground_point_count = 0
            self.last_nearest_depth_m = None
            self.last_cloud_ns = self._now_ns()
            return

        x = xyz[:, 0]
        y = xyz[:, 1]
        z = xyz[:, 2]

        valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        valid &= z >= self.target_min_range_m
        valid &= z <= self.target_max_range_m
        valid &= np.abs(x) <= self.max_abs_x_m
        valid &= y >= self.min_y_m
        valid &= y <= self.max_y_m

        filtered = xyz[valid]
        self.last_filtered_point_count = int(filtered.shape[0])
        if filtered.shape[0] < self.min_cluster_points:
            self.last_cluster_candidate_count = 0
            self.last_selected_cluster_width_m = None
            self.last_foreground_point_count = 0
            self.last_nearest_depth_m = None
            self.last_cloud_ns = self._now_ns()
            return

        nearest_depth = float(np.percentile(filtered[:, 2], 10))
        foreground_limit = nearest_depth + self.foreground_depth_window_m
        foreground = filtered[filtered[:, 2] <= foreground_limit]
        self.last_nearest_depth_m = nearest_depth
        self.last_foreground_point_count = int(foreground.shape[0])
        if foreground.shape[0] >= self.min_cluster_points:
            filtered = foreground

        had_recent_target = (
            self.latest_target is not None
            and self.last_target_seen_ns is not None
            and (self._now_ns() - self.last_target_seen_ns) <= int(self.target_memory_sec * 1e9)
        )

        selected = self._select_target_cluster(filtered)
        if selected is None:
            self.last_selected_cluster_width_m = None
            self.last_cloud_ns = self._now_ns()
            return

        if not had_recent_target and not self._is_plausible_acquisition(selected):
            self.last_selected_cluster_width_m = float(selected.get("width", 0.0))
            self.last_cloud_ns = self._now_ns()
            return

        prev = self.latest_target
        now_ns = self.last_cloud_ns
        if (
            prev
            and self.last_target_seen_ns is not None
            and (now_ns - self.last_target_seen_ns) <= int(self.target_memory_sec * 1e9)
        ):
            alpha = self.target_smoothing_alpha
            smoothed_x = alpha * selected["x"] + (1.0 - alpha) * float(
                prev.get("x", selected["x"])
            )
            smoothed_z = alpha * selected["distance"] + (1.0 - alpha) * float(
                prev.get("distance", selected["distance"])
            )
            selected["x"] = smoothed_x
            selected["distance"] = smoothed_z
            selected["bearing"] = math.atan2(smoothed_x, max(smoothed_z, 1e-3))

        selected["frame_id"] = msg.header.frame_id
        completed_ns = self._now_ns()
        selected["stamp_ns"] = completed_ns
        self.last_selected_cluster_width_m = float(selected.get("width", 0.0))
        self.latest_target = selected
        self.last_target_seen_ns = completed_ns
        self.last_cloud_ns = completed_ns

    def _select_target_cluster(self, points: np.ndarray) -> dict[str, Any] | None:
        x_values = points[:, 0]
        z_values = points[:, 2]
        previous_x = None
        previous_distance = None
        now_ns = self._now_ns()
        if (
            self.latest_target is not None
            and self.last_target_seen_ns is not None
            and (now_ns - self.last_target_seen_ns) <= int(self.target_memory_sec * 1e9)
        ):
            previous_x = float(self.latest_target.get("x", 0.0))
            previous_distance = float(self.latest_target.get("distance", self.target_desired_distance_m))

        best_cluster = None
        best_score = -1e18
        candidate_count = 0

        min_x = float(np.min(x_values))
        max_x = float(np.max(x_values))
        if not math.isfinite(min_x) or not math.isfinite(max_x):
            self.last_cluster_candidate_count = 0
            return None

        window_widths = np.linspace(0.18, self.max_cluster_width_m, num=6)
        for width in window_widths:
            step = max(0.04, width * 0.35)
            center = min_x + width * 0.5
            end_center = max_x - width * 0.5
            if center > end_center:
                center = 0.5 * (min_x + max_x)
                end_center = center

            while center <= end_center + 1e-6:
                mask = np.abs(x_values - center) <= (width * 0.5)
                count = int(np.count_nonzero(mask))
                if count >= self.min_cluster_points:
                    cluster_points = points[mask]
                    observed_width = float(np.max(cluster_points[:, 0]) - np.min(cluster_points[:, 0]))
                    if observed_width <= self.max_cluster_width_m:
                        candidate_count += 1
                        median_x = float(np.median(cluster_points[:, 0]))
                        median_z = float(np.median(cluster_points[:, 2]))
                        cluster = {
                            "x": median_x,
                            "distance": median_z,
                            "bearing": math.atan2(median_x, max(median_z, 1e-3)),
                            "count": count,
                            "width": observed_width,
                        }
                        score = float(count) * 0.05
                        score -= abs(median_x) * 1.5
                        score -= abs(median_z - self.target_desired_distance_m) * 0.35
                        score -= observed_width * 0.35
                        if previous_x is not None and previous_distance is not None:
                            continuity = math.hypot(
                                median_x - previous_x,
                                median_z - previous_distance,
                            )
                            score -= continuity * 3.5
                        if score > best_score:
                            best_score = score
                            best_cluster = cluster
                center += step

        self.last_cluster_candidate_count = candidate_count

        return best_cluster

    def _append_cluster(self, clusters: list[dict[str, Any]], cluster_points: np.ndarray) -> None:
        if cluster_points.shape[0] < self.min_cluster_points:
            return

        x = cluster_points[:, 0]
        z = cluster_points[:, 2]
        width = float(np.max(x) - np.min(x))
        if width > self.max_cluster_width_m:
            return

        median_x = float(np.median(x))
        median_z = float(np.median(z))
        if not math.isfinite(median_x) or not math.isfinite(median_z):
            return

        clusters.append(
            {
                "x": median_x,
                "distance": median_z,
                "bearing": math.atan2(median_x, max(median_z, 1e-3)),
                "count": int(cluster_points.shape[0]),
                "width": width,
            }
        )

    def _target_is_fresh(self, now_ns: int) -> bool:
        return (
            self.latest_target is not None
            and self.last_target_seen_ns is not None
            and (now_ns - self.last_target_seen_ns) <= int(self.lost_timeout_sec * 1e9)
        )

    def _is_plausible_acquisition(self, target: dict[str, Any]) -> bool:
        bearing = abs(float(target.get("bearing", 0.0)))
        distance = float(target.get("distance", 0.0))
        width = float(target.get("width", 0.0))
        points = int(target.get("count", 0))
        return (
            bearing <= self.acquire_max_abs_bearing_rad
            and self.target_min_range_m <= distance <= self.acquire_max_distance_m
            and self.acquire_min_width_m <= width <= self.acquire_max_width_m
            and points >= self.acquire_min_points
        )

    def _scan_is_fresh(self, now_ns: int) -> bool:
        return self.last_scan_ns is not None and (now_ns - self.last_scan_ns) <= int(
            self.scan_timeout_sec * 1e9
        )

    def _cloud_is_fresh(self, now_ns: int) -> bool:
        return self.last_cloud_ns is not None and (now_ns - self.last_cloud_ns) <= int(
            self.cloud_timeout_sec * 1e9
        )

    def _reacquire_is_allowed(self, now_ns: int) -> bool:
        return (
            self.latest_target is not None
            and self.last_target_seen_ns is not None
            and (now_ns - self.last_target_seen_ns) <= int(self.reacquire_timeout_sec * 1e9)
        )

    def _get_stable_bearing(self, bearing: float) -> float:
        if self.filtered_bearing is None:
            self.filtered_bearing = bearing
        else:
            alpha = self.target_smoothing_alpha
            self.filtered_bearing = (1.0 - alpha) * self.filtered_bearing + alpha * bearing

        stable_bearing = self.filtered_bearing
        if abs(stable_bearing) <= self.bearing_deadband_rad:
            return 0.0

        current_sign = 1 if stable_bearing > 0.0 else -1
        if (
            self.last_turn_bearing_sign != 0
            and current_sign != self.last_turn_bearing_sign
            and abs(stable_bearing) < self.bearing_reverse_guard_rad
        ):
            return 0.0

        return stable_bearing

    def _build_reacquire_command(self) -> Twist:
        cmd = Twist()
        bearing = self.filtered_bearing
        if bearing is None and self.latest_target is not None:
            bearing = float(self.latest_target.get("bearing", 0.0))

        sign = 0
        if bearing is not None and abs(bearing) > 1e-4:
            sign = 1 if bearing > 0.0 else -1
        elif self.last_turn_bearing_sign != 0:
            sign = self.last_turn_bearing_sign

        if sign == 0:
            return cmd

        desired_angular = -sign * self.reacquire_angular_speed_radps
        cmd.angular.z = self._apply_angular_damping(desired_angular)
        return self._smooth_command(cmd)

    def _apply_angular_damping(self, desired_angular: float) -> float:
        measured_angular = self.current_angular_velocity_z
        if abs(measured_angular) < self.angular_velocity_deadband_radps:
            measured_angular = 0.0

        damped = desired_angular - self.angular_velocity_damping_gain * measured_angular
        if abs(desired_angular) > 1e-4 and damped * desired_angular < 0.0:
            damped = 0.0

        return _clamp(
            damped,
            -self.max_angular_speed_radps,
            self.max_angular_speed_radps,
        )

    def _build_command(self, target: dict[str, Any]) -> Twist:
        distance = float(target.get("distance", 0.0))
        raw_bearing = float(target.get("bearing", 0.0))
        width = float(target.get("width", 0.0))
        bearing = self._get_stable_bearing(raw_bearing)
        distance_error = distance - self.target_desired_distance_m

        cmd = Twist()
        if width > self.target_max_width_for_motion_m:
            return self._smooth_command(cmd)

        if abs(distance_error) > self.distance_deadband_m and distance_error > 0.0:
            if abs(bearing) <= self.align_stop_bearing_rad:
                cmd.linear.x = _clamp(
                    self.linear_kp * distance_error,
                    0.0,
                    self.max_linear_speed_mps,
                )
            else:
                cmd.linear.x = 0.0

        if cmd.linear.x > 0.0 and self.bearing_slowdown_rad > 1e-6:
            bearing_scale = 1.0 - min(abs(bearing), self.bearing_slowdown_rad) / self.bearing_slowdown_rad
            cmd.linear.x *= max(0.0, bearing_scale)

        if abs(bearing) > self.bearing_deadband_rad:
            desired_angular = _clamp(
                -self.angular_kp * bearing,
                -self.max_angular_speed_radps,
                self.max_angular_speed_radps,
            )
            cmd.angular.z = self._apply_angular_damping(desired_angular)

        if abs(bearing) > self.turn_only_bearing_rad:
            cmd.linear.x = 0.0

        if abs(bearing) > self.bearing_deadband_rad:
            self.last_turn_bearing_sign = 1 if bearing > 0.0 else -1

        return self._smooth_command(cmd)

    def _smooth_command(self, target: Twist) -> Twist:
        alpha = self.command_smoothing_alpha
        smoothed = Twist()

        if abs(target.linear.x) < 1e-4:
            decayed_linear = (1.0 - alpha) * float(self.last_command.linear.x)
            smoothed.linear.x = 0.0 if abs(decayed_linear) < 0.01 else decayed_linear
        else:
            smoothed.linear.x = (
                (1.0 - alpha) * float(self.last_command.linear.x)
                + alpha * float(target.linear.x)
            )

        if abs(target.angular.z) < 1e-4:
            decayed_angular = (1.0 - alpha) * float(self.last_command.angular.z)
            smoothed.angular.z = 0.0 if abs(decayed_angular) < 0.03 else decayed_angular
        else:
            angular_alpha = alpha
            if float(target.angular.z) * float(self.last_command.angular.z) < 0.0:
                angular_alpha *= 0.45
            smoothed.angular.z = (
                (1.0 - angular_alpha) * float(self.last_command.angular.z)
                + angular_alpha * float(target.angular.z)
            )

        self.last_command = smoothed
        return smoothed

    def _on_control_timer(self) -> None:
        now_ns = self._now_ns()
        command = _zero_twist()
        state = "waiting_cloud"

        if self._any_bumper_hit():
            state = "blocked_bumper"
        elif not self._cloud_is_fresh(now_ns):
            state = "waiting_cloud"
        elif not self._scan_is_fresh(now_ns):
            state = "waiting_scan"
        elif (
            self.front_scan_distance_m is not None
            and self.front_scan_distance_m <= self.scan_emergency_stop_distance_m
        ):
            state = "blocked_scan"
        elif not self._target_is_fresh(now_ns):
            if self._reacquire_is_allowed(now_ns):
                command = self._build_reacquire_command()
                state = "reacquiring" if abs(command.angular.z) >= 1e-4 else "target_lost"
            else:
                state = "target_lost"
        else:
            target = self.latest_target or {}
            command = self._build_command(target)
            if abs(command.linear.x) < 1e-4 and abs(command.angular.z) < 1e-4:
                state = "holding_distance"
            elif abs(command.linear.x) < 1e-4 and abs(command.angular.z) >= 1e-4:
                state = "aligning"
            else:
                state = "tracking"

        if state in {"blocked_bumper", "waiting_cloud", "waiting_scan", "blocked_scan"}:
            self.last_command = _zero_twist()
            self.filtered_bearing = None
            self.last_turn_bearing_sign = 0
        elif state == "target_lost":
            self.last_command = _zero_twist()
            self.filtered_bearing = None
            self.last_turn_bearing_sign = 0

        self.cmd_publisher.publish(command)
        self._publish_status(state, command=command)

    def _publish_status(self, state: str, *, command: Twist) -> None:
        now_ns = self._now_ns()
        target = self.latest_target or {}
        target_visible = self._target_is_fresh(now_ns)
        payload = {
            "active": True,
            "state": state,
            "cmd_vel": {
                "linear_x": round(float(command.linear.x), 4),
                "angular_z": round(float(command.angular.z), 4),
            },
            "target_visible": target_visible,
            "target_distance_m": round(float(target.get("distance", 0.0)), 4) if target_visible else None,
            "target_bearing_rad": round(float(target.get("bearing", 0.0)), 4) if target_visible else None,
            "target_points": int(target.get("count", 0)) if target_visible else 0,
            "target_width_m": (
                round(float(target.get("width", 0.0)), 4) if target_visible else None
            ),
            "front_scan_distance_m": (
                round(float(self.front_scan_distance_m), 4)
                if self.front_scan_distance_m is not None
                else None
            ),
            "robot_angular_velocity_z": round(float(self.current_angular_velocity_z), 4),
            "debug": {
                "sampled_points": self.last_sampled_point_count,
                "filtered_points": self.last_filtered_point_count,
                "foreground_points": self.last_foreground_point_count,
                "nearest_depth_m": (
                    round(float(self.last_nearest_depth_m), 4)
                    if self.last_nearest_depth_m is not None
                    else None
                ),
                "cluster_candidates": self.last_cluster_candidate_count,
                "selected_cluster_width_m": (
                    round(float(self.last_selected_cluster_width_m), 4)
                    if self.last_selected_cluster_width_m is not None
                    else None
                ),
            },
            "bumpers": {
                "left": self.bump_left_hit,
                "center": self.bump_center_hit,
                "right": self.bump_right_hit,
            },
            "cloud_fresh": self._cloud_is_fresh(now_ns),
            "scan_fresh": self._scan_is_fresh(now_ns),
            "updated_at_ns": now_ns,
        }

        text = json.dumps(payload, ensure_ascii=False)
        if text != self.last_status_text:
            self.status_publisher.publish(String(data=text))
            self.target_visible_publisher.publish(Bool(data=target_visible))
            self.last_status_text = text
            self.last_state = state

        if now_ns - self.last_status_write_ns >= int(self.status_write_interval_sec * 1e9):
            self._write_status(payload)
            self.last_status_write_ns = now_ns

    def _write_status(self, payload: dict[str, Any]) -> None:
        try:
            self.status_path.parent.mkdir(parents=True, exist_ok=True)
            self.status_path.write_text(
                json.dumps(payload, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
        except OSError as exc:
            self.get_logger().warning(f"Failed to write follow status: {exc}")

    def destroy_node(self) -> bool:
        try:
            self.cmd_publisher.publish(_zero_twist())
            self._write_status(
                {
                    "active": False,
                    "state": "stopped",
                    "target_visible": False,
                    "updated_at_ns": self._now_ns(),
                }
            )
        except Exception:
            pass
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PersonFollowController()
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
