#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
XACRO_FILE="${1:-$PACKAGE_DIR/urdf/robot.urdf.xacro}"
POLL_SECONDS="${POLL_SECONDS:-1}"

if [[ ! -f "$XACRO_FILE" ]]; then
  echo "Xacro file not found: $XACRO_FILE" >&2
  exit 1
fi

publisher_pid=""

cleanup() {
  if [[ -n "${publisher_pid:-}" ]] && kill -0 "$publisher_pid" 2>/dev/null; then
    kill "$publisher_pid" 2>/dev/null || true
    wait "$publisher_pid" 2>/dev/null || true
  fi
}

start_publisher() {
  cleanup
  echo "Starting robot_state_publisher with $XACRO_FILE"
  ros2 run robot_state_publisher robot_state_publisher \
    --ros-args -p robot_description:="$(xacro "$XACRO_FILE")" &
  publisher_pid=$!
}

trap 'cleanup; exit 0' INT TERM EXIT

last_mtime="$(stat -c %Y "$XACRO_FILE")"
start_publisher

while true; do
  sleep "$POLL_SECONDS"
  current_mtime="$(stat -c %Y "$XACRO_FILE")"
  if [[ "$current_mtime" != "$last_mtime" ]]; then
    last_mtime="$current_mtime"
    echo "Detected change in $XACRO_FILE, restarting robot_state_publisher"
    start_publisher
  fi
done
