#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"

build_and_source

TELEOP_SPEED="${ROBOT_TELEOP_SPEED:-0.20}"
TELEOP_TURN="${ROBOT_TELEOP_TURN:-0.40}"

echo "Starting teleop on /cmd_vel with speed=${TELEOP_SPEED} m/s turn=${TELEOP_TURN} rad/s" >&2

ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args \
  -p speed:="$TELEOP_SPEED" \
  -p turn:="$TELEOP_TURN" \
  --remap cmd_vel:=/cmd_vel \
  "$@"
