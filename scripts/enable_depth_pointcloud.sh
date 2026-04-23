#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"

source_ros_env

echo "Enabling RealSense point cloud output" >&2

timeout 15s bash -lc '
  until ros2 node info /camera/camera >/dev/null 2>&1; do
    sleep 0.2
  done

  ros2 param set /camera/camera pointcloud__neon_.allow_no_texture_points true >/dev/null
  ros2 param set /camera/camera pointcloud__neon_.enable true >/dev/null

  until ros2 topic list | grep -qx "/camera/camera/depth/color/points"; do
    sleep 0.2
  done
'

echo "Depth point cloud topic is ready: /camera/camera/depth/color/points" >&2
