#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"

source_ros_env

echo "Triggering AMCL global localization" >&2

attempt=1
max_attempts=4
while (( attempt <= max_attempts )); do
  if output="$(timeout 25s ros2 service call /reinitialize_global_localization std_srvs/srv/Empty '{}' 2>&1)"; then
    printf '%s\n' "$output"
    exit 0
  fi

  printf '%s\n' "$output" >&2
  echo "Global localization attempt ${attempt}/${max_attempts} failed; retrying..." >&2
  attempt=$((attempt + 1))
  sleep 1
done

echo "Failed to call /reinitialize_global_localization after ${max_attempts} attempts" >&2
exit 1
