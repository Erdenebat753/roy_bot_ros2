#!/usr/bin/env python3

import math
from typing import Optional

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String


def copy_twist(msg: Twist) -> Twist:
    out = Twist()
    out.linear.x = msg.linear.x
    out.linear.y = msg.linear.y
    out.linear.z = msg.linear.z
    out.angular.x = msg.angular.x
    out.angular.y = msg.angular.y
    out.angular.z = msg.angular.z
    return out


def zero_twist() -> Twist:
    return Twist()


class CmdVelRelay(Node):
    def __init__(self) -> None:
        super().__init__("cmd_vel_relay")

        self.declare_parameter("input_topic", "/cmd_vel_nav")
        self.declare_parameter("output_topic", "/cmd_vel")
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("cmd_timeout_sec", 0.5)
        self.declare_parameter("enable_bumper_safety", False)
        self.declare_parameter("bumper_left_topic", "/bumper/left_hit")
        self.declare_parameter("bumper_center_topic", "/bumper/center_hit")
        self.declare_parameter("bumper_right_topic", "/bumper/right_hit")
        self.declare_parameter("stop_duration_sec", 0.15)
        self.declare_parameter("backoff_duration_sec", 0.45)
        self.declare_parameter("backoff_linear_speed_mps", 0.08)
        self.declare_parameter("side_escape_angular_speed_radps", 0.55)
        self.declare_parameter("enable_led_feedback", False)
        self.declare_parameter("led_command_topic", "/led/anim_cmd")
        self.declare_parameter("navigation_hold_topic", "/navigation/hold")
        self.declare_parameter(
            "navigate_to_pose_status_topic", "/navigate_to_pose/_action/status"
        )
        self.declare_parameter(
            "navigate_through_poses_status_topic", "/navigate_through_poses/_action/status"
        )
        self.declare_parameter("turn_signal_angular_threshold_radps", 0.20)
        self.declare_parameter("motion_linear_threshold_mps", 0.03)
        self.declare_parameter("goal_success_hold_sec", 2.0)

        input_topic = str(self.get_parameter("input_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.cmd_timeout_sec = float(self.get_parameter("cmd_timeout_sec").value)
        self.enable_bumper_safety = bool(self.get_parameter("enable_bumper_safety").value)
        self.stop_duration_sec = float(self.get_parameter("stop_duration_sec").value)
        self.backoff_duration_sec = float(self.get_parameter("backoff_duration_sec").value)
        self.backoff_linear_speed_mps = float(
            self.get_parameter("backoff_linear_speed_mps").value
        )
        self.side_escape_angular_speed_radps = float(
            self.get_parameter("side_escape_angular_speed_radps").value
        )
        self.enable_led_feedback = bool(self.get_parameter("enable_led_feedback").value)
        self.turn_signal_angular_threshold_radps = float(
            self.get_parameter("turn_signal_angular_threshold_radps").value
        )
        self.motion_linear_threshold_mps = float(
            self.get_parameter("motion_linear_threshold_mps").value
        )
        self.goal_success_hold_sec = float(
            self.get_parameter("goal_success_hold_sec").value
        )

        self.publisher = self.create_publisher(Twist, output_topic, 10)
        self.subscription = self.create_subscription(Twist, input_topic, self.on_cmd_vel, 10)
        self.led_publisher = None

        self.bump_left_hit = False
        self.bump_center_hit = False
        self.bump_right_hit = False
        self.external_hold = False
        self.external_hold_zero_latched = False

        if self.enable_bumper_safety:
            self.create_subscription(
                Bool,
                str(self.get_parameter("bumper_left_topic").value),
                self.on_left_bumper,
                10,
            )
            self.create_subscription(
                Bool,
                str(self.get_parameter("bumper_center_topic").value),
                self.on_center_bumper,
                10,
            )
            self.create_subscription(
                Bool,
                str(self.get_parameter("bumper_right_topic").value),
                self.on_right_bumper,
                10,
            )

        if self.enable_led_feedback:
            self.led_publisher = self.create_publisher(
                String,
                str(self.get_parameter("led_command_topic").value),
                10,
            )
            self.create_subscription(
                GoalStatusArray,
                str(self.get_parameter("navigate_to_pose_status_topic").value),
                self.on_navigate_to_pose_status,
                10,
            )
            self.create_subscription(
                GoalStatusArray,
                str(self.get_parameter("navigate_through_poses_status_topic").value),
                self.on_navigate_through_poses_status,
                10,
            )

        self.create_subscription(
            Bool,
            str(self.get_parameter("navigation_hold_topic").value),
            self.on_navigation_hold,
            10,
        )

        self.latest_cmd = zero_twist()
        self.last_cmd_time_ns: Optional[int] = None
        self.last_nav_turn_sign = 0.0

        self.mode = "pass_through"
        self.maneuver_start_ns: Optional[int] = None
        self.maneuver_cmd = zero_twist()
        self.active_trigger = ""

        self.last_published = zero_twist()
        self.last_led_command = ""
        self.last_goal_status = {}
        self.goal_success_until_ns: Optional[int] = None
        timer_period = 1.0 / max(self.publish_rate_hz, 1.0)
        self.create_timer(timer_period, self.on_timer)

        self.get_logger().info(
            f"cmd_vel relay started: input={input_topic}, output={output_topic}, "
            f"bumper_safety={self.enable_bumper_safety}, led_feedback={self.enable_led_feedback}"
        )

    def now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def any_bumper_hit(self) -> bool:
        return self.bump_left_hit or self.bump_center_hit or self.bump_right_hit

    def on_cmd_vel(self, msg: Twist) -> None:
        self.latest_cmd = copy_twist(msg)
        self.last_cmd_time_ns = self.now_ns()
        if abs(msg.angular.z) > 1e-3:
            self.last_nav_turn_sign = math.copysign(1.0, msg.angular.z)

    def on_left_bumper(self, msg: Bool) -> None:
        self._update_bumper_state("left", bool(msg.data))

    def on_center_bumper(self, msg: Bool) -> None:
        self._update_bumper_state("center", bool(msg.data))

    def on_right_bumper(self, msg: Bool) -> None:
        self._update_bumper_state("right", bool(msg.data))

    def on_navigate_to_pose_status(self, msg: GoalStatusArray) -> None:
        self._update_goal_status("navigate_to_pose", msg)

    def on_navigate_through_poses_status(self, msg: GoalStatusArray) -> None:
        self._update_goal_status("navigate_through_poses", msg)

    def on_navigation_hold(self, msg: Bool) -> None:
        hold = bool(msg.data)
        if hold == self.external_hold:
            return
        self.external_hold = hold
        if hold:
            self.external_hold_zero_latched = False
            self.get_logger().info("External navigation hold enabled; outputting zero cmd_vel")
        else:
            self.external_hold_zero_latched = False
            self.get_logger().info("External navigation hold cleared; restoring Nav2 cmd_vel passthrough")

    def _update_goal_status(self, source: str, msg: GoalStatusArray) -> None:
        if not msg.status_list:
            return
        status = int(msg.status_list[-1].status)
        previous = self.last_goal_status.get(source)
        self.last_goal_status[source] = status
        if status == GoalStatus.STATUS_SUCCEEDED and previous != GoalStatus.STATUS_SUCCEEDED:
            self.goal_success_until_ns = self.now_ns() + int(self.goal_success_hold_sec * 1e9)
        elif status in (
            GoalStatus.STATUS_ACCEPTED,
            GoalStatus.STATUS_EXECUTING,
            GoalStatus.STATUS_CANCELING,
        ):
            self.goal_success_until_ns = None

    def _update_bumper_state(self, side: str, state: bool) -> None:
        was_hit = self.any_bumper_hit()

        if side == "left":
            self.bump_left_hit = state
        elif side == "center":
            self.bump_center_hit = state
        elif side == "right":
            self.bump_right_hit = state

        is_hit = self.any_bumper_hit()
        if is_hit and not was_hit and self.mode == "pass_through":
            self.start_maneuver()
        elif not is_hit and was_hit and self.mode == "hold":
            self.mode = "pass_through"
            self.get_logger().info("Bumper cleared; returning cmd_vel control to Nav2")

    def start_maneuver(self) -> None:
        self.mode = "maneuver"
        self.maneuver_start_ns = self.now_ns()
        self.active_trigger = self.describe_trigger()
        self.maneuver_cmd = self.build_escape_cmd()
        self.get_logger().warn(
            f"Bumper hit detected ({self.active_trigger}); overriding cmd_vel with safety maneuver"
        )

    def describe_trigger(self) -> str:
        parts = []
        if self.bump_left_hit:
            parts.append("left")
        if self.bump_center_hit:
            parts.append("center")
        if self.bump_right_hit:
            parts.append("right")
        return "+".join(parts) if parts else "unknown"

    def build_escape_cmd(self) -> Twist:
        cmd = zero_twist()
        cmd.linear.x = -abs(self.backoff_linear_speed_mps)

        if self.bump_left_hit and not self.bump_right_hit:
            cmd.angular.z = -abs(self.side_escape_angular_speed_radps)
        elif self.bump_right_hit and not self.bump_left_hit:
            cmd.angular.z = abs(self.side_escape_angular_speed_radps)
        elif self.bump_center_hit:
            if self.last_nav_turn_sign < 0.0:
                cmd.angular.z = -abs(self.side_escape_angular_speed_radps)
            elif self.last_nav_turn_sign > 0.0:
                cmd.angular.z = abs(self.side_escape_angular_speed_radps)
            else:
                cmd.angular.z = 0.0

        return cmd

    def current_output_cmd(self) -> Twist:
        now_ns = self.now_ns()

        if self.external_hold:
            return zero_twist()

        if self.enable_bumper_safety:
            if self.mode == "pass_through" and self.any_bumper_hit():
                self.start_maneuver()

            if self.mode == "maneuver":
                elapsed_sec = 0.0
                if self.maneuver_start_ns is not None:
                    elapsed_sec = (now_ns - self.maneuver_start_ns) / 1e9

                if elapsed_sec < self.stop_duration_sec:
                    return zero_twist()

                if elapsed_sec < self.stop_duration_sec + self.backoff_duration_sec:
                    return copy_twist(self.maneuver_cmd)

                if self.any_bumper_hit():
                    self.mode = "hold"
                    self.get_logger().warn(
                        f"Bumper still pressed after safety maneuver ({self.active_trigger}); holding stop"
                    )
                    return zero_twist()

                self.mode = "pass_through"
                self.get_logger().info(
                    f"Safety maneuver finished ({self.active_trigger}); handing control back to Nav2"
                )

            if self.mode == "hold":
                return zero_twist()

        if self.last_cmd_time_ns is None:
            return zero_twist()

        age_sec = (now_ns - self.last_cmd_time_ns) / 1e9
        if age_sec > self.cmd_timeout_sec:
            return zero_twist()

        return copy_twist(self.latest_cmd)

    def should_publish(self, msg: Twist) -> bool:
        prev = self.last_published
        fields = (
            abs(prev.linear.x - msg.linear.x),
            abs(prev.linear.y - msg.linear.y),
            abs(prev.linear.z - msg.linear.z),
            abs(prev.angular.x - msg.angular.x),
            abs(prev.angular.y - msg.angular.y),
            abs(prev.angular.z - msg.angular.z),
        )
        return any(delta > 1e-4 for delta in fields)

    def current_led_command(self, msg: Twist) -> str:
        now_ns = self.now_ns()

        if self.enable_bumper_safety and self.any_bumper_hit():
            return "ANIM,6,255,0,0,28,80"

        if self.goal_success_until_ns is not None:
            if now_ns < self.goal_success_until_ns:
                return "ANIM,1,0,255,0,24,40"
            self.goal_success_until_ns = None

        if abs(msg.angular.z) >= self.turn_signal_angular_threshold_radps:
            if msg.angular.z > 0.0:
                return "ANIM,5,0,255,0,22,35"
            return "ANIM,4,0,255,0,22,35"

        if abs(msg.linear.x) >= self.motion_linear_threshold_mps:
            return "ANIM,1,0,0,255,12,40"

        return "ANIM,0,0,0,0,0,30"

    def update_led_feedback(self, msg: Twist) -> None:
        if self.led_publisher is None:
            return
        command = self.current_led_command(msg)
        if command == self.last_led_command:
            return
        self.led_publisher.publish(String(data=command))
        self.last_led_command = command

    def on_timer(self) -> None:
        msg = self.current_output_cmd()
        self.update_led_feedback(msg)

        # Avoid continuously republishing an unchanged zero command.
        # During manual mapping, direct-drive commands may publish to /cmd_vel
        # while no Nav2 command exists on /cmd_vel_nav. If the relay keeps
        # emitting zeroes every tick, it can stomp manual-drive commands.
        is_zero_cmd = (
            abs(msg.linear.x) <= 1e-4 and
            abs(msg.linear.y) <= 1e-4 and
            abs(msg.linear.z) <= 1e-4 and
            abs(msg.angular.x) <= 1e-4 and
            abs(msg.angular.y) <= 1e-4 and
            abs(msg.angular.z) <= 1e-4
        )

        if self.external_hold:
            if not self.external_hold_zero_latched or self.should_publish(msg):
                self.publisher.publish(msg)
                self.last_published = copy_twist(msg)
                self.external_hold_zero_latched = True
            return

        self.external_hold_zero_latched = False
        if is_zero_cmd and not self.should_publish(msg):
            return
        self.publisher.publish(msg)
        if self.should_publish(msg):
            self.last_published = copy_twist(msg)


def main() -> None:
    rclpy.init()
    node = CmdVelRelay()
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
