#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"

build_and_source
configure_graphics_env

ros2 launch mobile_robot_sim display.launch.py use_joint_state_publisher_gui:=true "$@"
