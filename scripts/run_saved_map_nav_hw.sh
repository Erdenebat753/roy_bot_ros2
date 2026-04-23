#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"
DEFAULT_PARAMS="$SCRIPT_DIR/../config/nav2_params_hw.yaml"
CMD_VEL_TOPIC="${ROBOT_HW_CMD_VEL_TOPIC:-/cmd_vel}"
ODOM_TOPIC="${ROBOT_HW_ODOM_TOPIC:-/odom}"
SCAN_TOPIC="${ROBOT_HW_SCAN_TOPIC:-/scan}"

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

MAPPING_POSE_PATH="${MAP_PATH%.yaml}.initial_pose.json"
POSE_SOURCE="${ROBOT_HW_INITIAL_POSE_SOURCE:-mapping_origin}"
POSE_PATH="${ROBOT_HW_INITIAL_POSE_PATH:-$MAPPING_POSE_PATH}"

if [[ -z "${ROBOT_HW_RESET_ODOM_ON_START+x}" ]]; then
  if [[ "$POSE_SOURCE" == "mapping_origin" && -f "$POSE_PATH" ]]; then
    export ROBOT_HW_RESET_ODOM_ON_START=1
    echo "Mapping-origin pose detected; defaulting to hardware odom reset so the robot respawns at the mapping reference pose." >&2
  else
    export ROBOT_HW_RESET_ODOM_ON_START=0
  fi
fi

PARAMS_ARG="params_file:=$DEFAULT_PARAMS"
USER_SET_INITIAL_POSE="0"
for arg in "$@"; do
  if [[ "$arg" == params_file:=* ]]; then
    PARAMS_ARG=""
  fi
  if [[ "$arg" == set_initial_pose:=* || "$arg" == x:=* || "$arg" == y:=* || "$arg" == z:=* || "$arg" == yaw:=* ]]; then
    USER_SET_INITIAL_POSE="1"
  fi
done

build_and_source
configure_graphics_env

if [[ "${ROBOT_HW_CLEANUP_LOCAL_NAV_ON_START:-1}" == "1" ]]; then
  echo "Cleaning up stale local navigation/RViz processes" >&2
  cleanup_sim_processes >/dev/null 2>&1 || true
  sleep 1
fi

if [[ "${ROBOT_HW_RESET_ODOM_ON_START:-0}" == "1" ]]; then
  "$SCRIPT_DIR/reset_hw_odom.sh" || {
    echo "Failed to reset hardware odom before navigation start" >&2
    exit 1
  }
  sleep 1
else
  echo "Skipping hardware odom reset before navigation start." >&2
  if [[ "$POSE_SOURCE" == "mapping_origin" && -f "$POSE_PATH" ]]; then
    echo "If this map is using the mapping-origin pose, not resetting odom can shift the robot away from the mapping reference pose." >&2
  fi
fi

AUTO_INITIAL_POSE_ARGS=()
if [[ "$USER_SET_INITIAL_POSE" != "1" && -f "$POSE_PATH" ]]; then
  mapfile -t AUTO_INITIAL_POSE_ARGS < <(
    python3 - "$POSE_PATH" <<'PY'
import json
import sys

with open(sys.argv[1], "r", encoding="utf-8") as handle:
    pose = json.load(handle)

print("set_initial_pose:=true")
print(f"x:={float(pose.get('x', 0.0))}")
print(f"y:={float(pose.get('y', 0.0))}")
print(f"z:={float(pose.get('z', 0.0))}")
print(f"yaw:={float(pose.get('yaw', 0.0))}")
PY
  )
  if [[ ${#AUTO_INITIAL_POSE_ARGS[@]} -gt 0 ]]; then
    echo "Using ${POSE_SOURCE} pose file: $POSE_PATH" >&2
    if [[ "$POSE_SOURCE" == "mapping_origin" ]]; then
      echo "Robot will auto-spawn at the mapping start pose for this map." >&2
    elif [[ "$POSE_SOURCE" == "last_pose" ]]; then
      echo "Robot will resume from the last AMCL-localized pose saved for this map." >&2
    fi
  fi
fi

if [[ ${#AUTO_INITIAL_POSE_ARGS[@]} -gt 0 ]]; then
  :
elif [[ "${ROBOT_HW_GLOBAL_LOCALIZE_ON_START:-0}" == "1" ]]; then
  (
    sleep "${ROBOT_HW_GLOBAL_LOCALIZE_DELAY_SEC:-6}"
    "$SCRIPT_DIR/global_localize_hw.sh" || true
  ) &
else
  if [[ ! -f "$POSE_PATH" ]]; then
    if [[ "$POSE_SOURCE" == "last_pose" ]]; then
      echo "No saved last-pose file found for this map: $POSE_PATH" >&2
    else
      echo "No saved initial pose sidecar found for this map: $POSE_PATH" >&2
    fi
  fi
  echo "Automatic global localization is disabled; set the initial pose in RViz with 2D Pose Estimate." >&2
  echo "Until you set the initial pose, RViz Fixed Frame is 'map' but AMCL will not publish map->odom yet, so the RobotModel may stay hidden." >&2
fi

echo "Using hardware navigation map: $MAP_PATH" >&2

if [[ -n "$PARAMS_ARG" ]]; then
  exec ros2 launch mobile_robot_sim hw_saved_map_nav.launch.py \
    map:="$MAP_PATH" \
    "$PARAMS_ARG" \
    "${AUTO_INITIAL_POSE_ARGS[@]}" \
    cmd_vel_topic:="$CMD_VEL_TOPIC" \
    odom_topic:="$ODOM_TOPIC" \
    scan_topic:="$SCAN_TOPIC" \
    "$@"
fi

exec ros2 launch mobile_robot_sim hw_saved_map_nav.launch.py \
  map:="$MAP_PATH" \
  "${AUTO_INITIAL_POSE_ARGS[@]}" \
  cmd_vel_topic:="$CMD_VEL_TOPIC" \
  odom_topic:="$ODOM_TOPIC" \
  scan_topic:="$SCAN_TOPIC" \
  "$@"
