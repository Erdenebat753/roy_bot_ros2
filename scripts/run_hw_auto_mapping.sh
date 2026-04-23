#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"
DEFAULT_PARAMS="$SCRIPT_DIR/../config/nav2_params_hw.yaml"
DEFAULT_SLAM_PARAMS="$SCRIPT_DIR/../config/slam_toolbox_hw.yaml"

PARAMS_ARG="params_file:=$DEFAULT_PARAMS"
SLAM_PARAMS_ARG="slam_params_file:=$DEFAULT_SLAM_PARAMS"

for arg in "$@"; do
  if [[ "$arg" == params_file:=* ]]; then
    PARAMS_ARG=""
  fi
  if [[ "$arg" == slam_params_file:=* ]]; then
    SLAM_PARAMS_ARG=""
  fi
done

cleanup_sim_processes
build_and_source
configure_graphics_env

if [[ "${ROBOT_HW_RESET_ODOM_ON_START:-1}" == "1" ]]; then
  "$SCRIPT_DIR/reset_hw_odom.sh" || {
    echo "Failed to reset hardware odom before automatic mapping start" >&2
    exit 1
  }
  sleep 1
else
  echo "Hardware odom reset before automatic mapping start is disabled by ROBOT_HW_RESET_ODOM_ON_START=0." >&2
fi

echo "Starting automatic hardware mapping with slam_toolbox + Nav2 exploration" >&2
echo "The robot will explore autonomously once Nav2 is active." >&2
echo "To finish early and save the current map, use the monitor Stop/Finish button or POST /mapping/stop." >&2

launch_args=()
if [[ -n "$PARAMS_ARG" ]]; then
  launch_args+=("$PARAMS_ARG")
fi
if [[ -n "$SLAM_PARAMS_ARG" ]]; then
  launch_args+=("$SLAM_PARAMS_ARG")
fi

exec ros2 launch mobile_robot_sim hw_auto_mapping.launch.py "${launch_args[@]}" "$@"
