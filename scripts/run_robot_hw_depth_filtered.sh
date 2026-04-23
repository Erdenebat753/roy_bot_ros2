#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONFIG_PATH="$SCRIPT_DIR/../config/nav2_params_hw_depth_filtered.yaml"

if [[ ! -f "$CONFIG_PATH" ]]; then
  echo "Depth filtered config not found: $CONFIG_PATH" >&2
  exit 1
fi

exec "$SCRIPT_DIR/run_robot_hw.sh" params_file:="$CONFIG_PATH" "$@"
