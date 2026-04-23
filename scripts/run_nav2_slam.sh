#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"

cleanup_sim_processes
build_and_source
configure_graphics_env

ros2 launch mobile_robot_sim nav2_slam.launch.py "$@"
