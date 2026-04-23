#!/usr/bin/env python3

import math
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class DepthObstacleCloud(Node):
    def __init__(self) -> None:
        super().__init__('depth_obstacle_cloud')

        self.declare_parameter('camera_node_name', '/camera/camera')
        self.declare_parameter('input_topic', '/camera/camera/depth/color/points')
        self.declare_parameter('output_topic', '/camera/depth/obstacles')
        self.declare_parameter('min_range_m', 0.15)
        self.declare_parameter('max_range_m', 1.50)
        self.declare_parameter('max_abs_x_m', 0.65)
        self.declare_parameter('min_y_m', -0.25)
        self.declare_parameter('max_y_m', 0.30)
        self.declare_parameter('row_stride', 8)
        self.declare_parameter('col_stride', 8)
        self.declare_parameter('max_points', 700)
        self.declare_parameter('max_publish_hz', 4.0)

        self._camera_node_name = self.get_parameter('camera_node_name').get_parameter_value().string_value
        self._min_range_m = float(self.get_parameter('min_range_m').value)
        self._max_range_m = float(self.get_parameter('max_range_m').value)
        self._max_abs_x_m = float(self.get_parameter('max_abs_x_m').value)
        self._min_y_m = float(self.get_parameter('min_y_m').value)
        self._max_y_m = float(self.get_parameter('max_y_m').value)
        self._row_stride = max(1, int(self.get_parameter('row_stride').value))
        self._col_stride = max(1, int(self.get_parameter('col_stride').value))
        self._max_points = max(1, int(self.get_parameter('max_points').value))

        max_publish_hz = float(self.get_parameter('max_publish_hz').value)
        self._min_publish_period_s = 0.0 if max_publish_hz <= 0.0 else 1.0 / max_publish_hz
        self._last_publish_ns = 0
        self._frames_seen = 0
        self._publish_logs = 0

        self._publisher = self.create_publisher(
            PointCloud2,
            self.get_parameter('output_topic').value,
            qos_profile_sensor_data,
        )
        self._subscription = self.create_subscription(
            PointCloud2,
            self.get_parameter('input_topic').value,
            self._point_cloud_callback,
            qos_profile_sensor_data,
        )

        self._params_enabled = False
        self._param_future = None
        self._param_client = AsyncParameterClient(self, self._camera_node_name)
        self._param_timer = self.create_timer(2.0, self._ensure_camera_pointcloud_enabled)

        self.get_logger().info(
            'Filtering depth cloud to near-field obstacles '
            f'(range {self._min_range_m:.2f}-{self._max_range_m:.2f} m, '
            f'|x|<={self._max_abs_x_m:.2f} m, y {self._min_y_m:.2f}..{self._max_y_m:.2f} m, '
            f'stride {self._row_stride}x{self._col_stride}, max_points={self._max_points})'
        )

    def _ensure_camera_pointcloud_enabled(self) -> None:
        if self._params_enabled:
            self._param_timer.cancel()
            return

        if self._param_future is not None:
            if not self._param_future.done():
                return
            try:
                response = self._param_future.result()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(f'Failed to enable camera point cloud: {exc}')
                self._param_future = None
                return

            results = getattr(response, 'results', [])
            if results and all(result.successful for result in results):
                self._params_enabled = True
                self._param_timer.cancel()
                self.get_logger().info('Camera point cloud output enabled on RealSense node')
                return

            self.get_logger().warning('Camera point cloud parameter update did not fully succeed; retrying')
            self._param_future = None
            return

        if not self._param_client.services_are_ready():
            self.get_logger().debug('Waiting for camera parameter service')
            return

        params = [
            Parameter(
                'pointcloud__neon_.allow_no_texture_points',
                Parameter.Type.BOOL,
                True,
            ).to_parameter_msg(),
            Parameter(
                'pointcloud__neon_.enable',
                Parameter.Type.BOOL,
                True,
            ).to_parameter_msg(),
        ]
        self._param_future = self._param_client.set_parameters(params)

    def _point_cloud_callback(self, msg: PointCloud2) -> None:
        try:
            now = self.get_clock().now()
            if self._min_publish_period_s > 0.0:
                if (now.nanoseconds - self._last_publish_ns) < int(self._min_publish_period_s * 1e9):
                    return

            points = point_cloud2.read_points_numpy(
                msg,
                field_names=['x', 'y', 'z'],
                skip_nans=False,
                reshape_organized_cloud=True,
            )

            if points.ndim == 3:
                sampled = points[::self._row_stride, ::self._col_stride, :]
            else:
                step = max(self._row_stride, self._col_stride)
                sampled = points[::step]

            xyz = sampled.reshape(-1, 3).astype(np.float32, copy=False)
            x = xyz[:, 0]
            y = xyz[:, 1]
            z = xyz[:, 2]

            valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
            valid &= z >= self._min_range_m
            valid &= z <= self._max_range_m
            valid &= np.abs(x) <= self._max_abs_x_m
            valid &= y >= self._min_y_m
            valid &= y <= self._max_y_m

            filtered = xyz[valid]
            if filtered.shape[0] == 0:
                output = point_cloud2.create_cloud_xyz32(
                    msg.header,
                    np.empty((0, 3), dtype=np.float32),
                )
                self._publisher.publish(output)
                self._last_publish_ns = now.nanoseconds
                if self._publish_logs < 3:
                    self._publish_logs += 1
                    self.get_logger().warning(
                        f'Published empty filtered cloud from {xyz.shape[0]} sampled points '
                        f'in frame {msg.header.frame_id}'
                    )
                return

            if filtered.shape[0] > self._max_points:
                step = int(math.ceil(filtered.shape[0] / self._max_points))
                filtered = filtered[::step]

            output = point_cloud2.create_cloud_xyz32(msg.header, filtered)
            self._publisher.publish(output)
            self._last_publish_ns = now.nanoseconds

            self._frames_seen += 1
            if self._publish_logs < 3 or self._frames_seen % 60 == 0:
                self._publish_logs += 1
                self.get_logger().info(
                    f'Published filtered obstacle cloud with {filtered.shape[0]} points '
                    f'from {xyz.shape[0]} sampled points in frame {msg.header.frame_id}'
                )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'depth obstacle callback failed: {exc}', throttle_duration_sec=2.0)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = DepthObstacleCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
