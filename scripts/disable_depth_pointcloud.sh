#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"

source_ros_env

echo "Disabling RealSense point cloud output" >&2

timeout 15s bash -lc '
  until ros2 node info /camera/camera >/dev/null 2>&1; do
    sleep 0.2
  done

  ros2 param set /camera/camera pointcloud__neon_.enable false >/dev/null
'

echo "Depth point cloud output disabled" >&2
