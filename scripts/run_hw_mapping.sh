#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"

cleanup_sim_processes
build_and_source
configure_graphics_env

if [[ "${ROBOT_HW_RESET_ODOM_ON_START:-1}" == "1" ]]; then
  "$SCRIPT_DIR/reset_hw_odom.sh" || {
    echo "Failed to reset hardware odom before mapping start" >&2
    exit 1
  }
  sleep 1
else
  echo "Hardware odom reset before mapping start is disabled by ROBOT_HW_RESET_ODOM_ON_START=0." >&2
fi

echo "Starting hardware mapping with slam_toolbox on /scan" >&2
echo "When you are ready to save, use: ./scripts/save_hw_map.sh /absolute/path/to/map_name" >&2
echo "This also stores the mapping start pose so run_robot_hw.sh can auto-set the initial pose later." >&2
echo "To make that map active immediately after saving, use: ./scripts/activate_hw_map.sh /absolute/path/to/map_name" >&2

exec ros2 launch mobile_robot_sim hw_mapping.launch.py "$@"
