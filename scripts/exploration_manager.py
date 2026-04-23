#!/usr/bin/env python3

from __future__ import annotations

import json
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node


class ExplorationManager(Node):
    def __init__(self) -> None:
        super().__init__("exploration_manager")
        self.declare_parameter("map_name", "default_map")
        self.declare_parameter("status_path", "")
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("goal_interval_sec", 3.0)
        self.declare_parameter("frontier_stride", 4)
        self.declare_parameter("min_frontiers_to_continue", 3)

        self.map_name = str(self.get_parameter("map_name").value)
        self.status_path = Path(str(self.get_parameter("status_path").value or "/tmp/exploration_status.json"))
        self.goal_interval_sec = float(self.get_parameter("goal_interval_sec").value)
        self.frontier_stride = max(1, int(self.get_parameter("frontier_stride").value))
        self.min_frontiers_to_continue = max(1, int(self.get_parameter("min_frontiers_to_continue").value))

        self._map: OccupancyGrid | None = None
        self._odom: Odometry | None = None
        self._active_goal = False
        self._last_goal: tuple[float, float] | None = None
        self._state = "starting"

        self.create_subscription(OccupancyGrid, str(self.get_parameter("map_topic").value), self._on_map, 10)
        self.create_subscription(Odometry, str(self.get_parameter("odom_topic").value), self._on_odom, 10)
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.create_timer(self.goal_interval_sec, self._tick)
        self.create_timer(1.0, self._write_status)

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = msg

    def _on_odom(self, msg: Odometry) -> None:
        self._odom = msg

    def _tick(self) -> None:
        if self._active_goal or self._map is None or self._odom is None:
            return
        frontiers = self._extract_frontiers(self._map)
        if len(frontiers) < self.min_frontiers_to_continue:
            self._state = "completed"
            return
        target = self._choose_frontier(frontiers)
        if target is None:
            self._state = "completed"
            return
        self._send_goal(*target)

    def _extract_frontiers(self, msg: OccupancyGrid) -> list[tuple[float, float]]:
        width = msg.info.width
        height = msg.info.height
        if width == 0 or height == 0:
            return []
        data = list(msg.data)
        origin_x = msg.info.origin.position.x
        origin_y = msg.info.origin.position.y
        resolution = msg.info.resolution

        def cell(x: int, y: int) -> int:
            return data[y * width + x]

        frontiers: list[tuple[float, float]] = []
        for y in range(1, height - 1, self.frontier_stride):
            for x in range(1, width - 1, self.frontier_stride):
                if cell(x, y) != 0:
                    continue
                neighbors = [
                    cell(x - 1, y), cell(x + 1, y),
                    cell(x, y - 1), cell(x, y + 1),
                ]
                if -1 not in neighbors:
                    continue
                wx = origin_x + (x + 0.5) * resolution
                wy = origin_y + (y + 0.5) * resolution
                frontiers.append((wx, wy))
        return frontiers

    def _choose_frontier(self, frontiers: list[tuple[float, float]]) -> tuple[float, float] | None:
        if self._odom is None:
            return None
        rx = self._odom.pose.pose.position.x
        ry = self._odom.pose.pose.position.y
        ranked = sorted(frontiers, key=lambda p: (p[0] - rx) ** 2 + (p[1] - ry) ** 2)
        for target in ranked:
            if self._last_goal is None:
                return target
            if math.hypot(target[0] - self._last_goal[0], target[1] - self._last_goal[1]) > 0.2:
                return target
        return ranked[0] if ranked else None

    def _send_goal(self, x: float, y: float) -> None:
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self._state = "waiting_for_nav2"
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.w = 1.0
        self._active_goal = True
        self._last_goal = (x, y)
        self._state = "navigating"
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future) -> None:
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self._active_goal = False
            self._state = "goal_rejected"
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._goal_result_callback)

    def _goal_result_callback(self, future) -> None:
        self._active_goal = False
        try:
            result = future.result()
            status = getattr(result, "status", None)
            self._state = "goal_succeeded" if status == 4 else f"goal_status_{status}"
        except Exception:
            self._state = "goal_failed"

    def _write_status(self) -> None:
        coverage = 0.0
        frontier_count = 0
        if self._map is not None and self._map.data:
            known = sum(1 for value in self._map.data if value >= 0)
            coverage = known / max(1, len(self._map.data))
            frontier_count = len(self._extract_frontiers(self._map))
        payload = {
            "state": self._state,
            "map_name": self.map_name,
            "coverage": round(coverage, 4),
            "frontier_count": frontier_count,
            "active_goal": self._active_goal,
            "last_goal": self._last_goal,
        }
        self.status_path.parent.mkdir(parents=True, exist_ok=True)
        self.status_path.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")


def main() -> None:
    rclpy.init()
    node = ExplorationManager()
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
