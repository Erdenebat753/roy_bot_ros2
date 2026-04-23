#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"
DEFAULT_PARAMS="$SCRIPT_DIR/../config/nav2_params_rpp.yaml"

if [[ $# -lt 1 ]]; then
  echo "Usage: $0 /absolute/path/to/map.yaml [extra ros2 launch args...]" >&2
  exit 1
fi

MAP_PATH="$1"
shift

if [[ ! -f "$MAP_PATH" ]]; then
  echo "Map file not found: $MAP_PATH" >&2
  exit 1
fi

PARAMS_ARG="params_file:=$DEFAULT_PARAMS"
for arg in "$@"; do
  if [[ "$arg" == params_file:=* ]]; then
    PARAMS_ARG=""
    break
  fi
done

cleanup_sim_processes
build_and_source
configure_graphics_env

if [[ -n "$PARAMS_ARG" ]]; then
  exec ros2 launch mobile_robot_sim saved_map_nav.launch.py map:="$MAP_PATH" "$PARAMS_ARG" "$@"
fi

exec ros2 launch mobile_robot_sim saved_map_nav.launch.py map:="$MAP_PATH" "$@"
