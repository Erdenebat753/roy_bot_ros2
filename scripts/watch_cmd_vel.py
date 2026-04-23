#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class CmdVelWatcher(Node):
    def __init__(self) -> None:
        super().__init__("cmd_vel_watcher")
        self.declare_parameter("topic", "/cmd_vel")
        topic = str(self.get_parameter("topic").value)
        self.subscription = self.create_subscription(Twist, topic, self.on_msg, 20)
        self.get_logger().info(f"Watching {topic}")

    def on_msg(self, msg: Twist) -> None:
        now = self.get_clock().now().to_msg()
        print(
            f"{now.sec}.{now.nanosec:09d} "
            f"lin_x={msg.linear.x:+.3f} "
            f"ang_z={msg.angular.z:+.3f}"
        )


def main() -> None:
    rclpy.init()
    node = CmdVelWatcher()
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
