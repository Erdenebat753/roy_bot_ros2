#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"

LINEAR_X="${1:-0.0}"
ANGULAR_Z="${2:-0.0}"
DURATION_SEC="${3:-1.0}"
RATE_HZ="${4:-10}"

build_and_source >/dev/null

cleanup() {
  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
    >/dev/null 2>&1 || true
}

trap cleanup EXIT INT TERM

timeout "${DURATION_SEC}s" \
  ros2 topic pub -r "$RATE_HZ" /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: ${LINEAR_X}, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: ${ANGULAR_Z}}}"
