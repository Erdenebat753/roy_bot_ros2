#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"

source_ros_env

echo "Resetting /pi3_hw_bridge odom state" >&2

attempt=1
max_attempts=4
while (( attempt <= max_attempts )); do
  if ! timeout 5s ros2 service list 2>/dev/null | grep -qx '/pi3_hw_bridge/reset_odom'; then
    echo "/pi3_hw_bridge/reset_odom service is not visible yet" >&2
    echo "Reset odom attempt ${attempt}/${max_attempts} failed; retrying..." >&2
    attempt=$((attempt + 1))
    sleep 1
    continue
  fi

  if output="$(timeout 10s ros2 service call /pi3_hw_bridge/reset_odom std_srvs/srv/Trigger '{}' 2>&1)"; then
    printf '%s\n' "$output"
    exit 0
  fi

  printf '%s\n' "$output" >&2
  echo "Reset odom attempt ${attempt}/${max_attempts} failed; retrying..." >&2
  attempt=$((attempt + 1))
  sleep 1
done

echo "Failed to reset /pi3_hw_bridge odom after ${max_attempts} attempts" >&2
exit 1
