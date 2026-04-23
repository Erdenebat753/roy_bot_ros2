#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONFIG_PATH="$SCRIPT_DIR/../config/nav2_params_hw_depth_voxel.yaml"

if [[ ! -f "$CONFIG_PATH" ]]; then
  echo "Depth voxel config not found: $CONFIG_PATH" >&2
  exit 1
fi

"$SCRIPT_DIR/enable_depth_pointcloud.sh"

exec "$SCRIPT_DIR/run_robot_hw.sh" params_file:="$CONFIG_PATH" "$@"
