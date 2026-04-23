#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
PACKAGE_NAME="mobile_robot_sim"
PACKAGE_ENV_FILE="${MOBILE_ROBOT_SIM_ENV_FILE:-$PACKAGE_DIR/.env}"
ROS_DISTRO_DEFAULT="${ROS_DISTRO_DEFAULT:-jazzy}"
ROS_CYCLONE_ENV_FILE="${ROS_CYCLONE_ENV_FILE:-$HOME/ros2_cyclone_env.sh}"
ROS_DOMAIN_ID_DEFAULT="${ROS_DOMAIN_ID_DEFAULT:-7}"

COLCON_ROOT="${COLCON_ROOT:-$PACKAGE_DIR/.colcon}"
BUILD_BASE="${BUILD_BASE:-$COLCON_ROOT/build}"
INSTALL_BASE="${INSTALL_BASE:-$COLCON_ROOT/install}"
LOG_BASE="${LOG_BASE:-$COLCON_ROOT/log}"
ROS_LOG_DIR_DEFAULT="${ROS_LOG_DIR:-$PACKAGE_DIR/.ros/log}"

load_package_env() {
  if [[ ! -f "$PACKAGE_ENV_FILE" ]]; then
    return
  fi

  eval "$(
    python3 - "$PACKAGE_ENV_FILE" <<'PY'
import shlex
import sys
from pathlib import Path

env_path = Path(sys.argv[1])
for raw_line in env_path.read_text(encoding="utf-8").splitlines():
    line = raw_line.strip()
    if not line or line.startswith("#") or "=" not in line:
        continue
    key, value = line.split("=", 1)
    key = key.strip()
    value = value.strip().strip('"').strip("'")
    print(f"export {key}={shlex.quote(value)}")
PY
  )"
}

build_and_source() {
  mkdir -p "$BUILD_BASE" "$INSTALL_BASE" "$LOG_BASE" "$ROS_LOG_DIR_DEFAULT"
  colcon \
    --log-base "$LOG_BASE" \
    build \
    --packages-select "$PACKAGE_NAME" \
    --base-paths "$PACKAGE_DIR" \
    --build-base "$BUILD_BASE" \
    --install-base "$INSTALL_BASE"

  export COLCON_TRACE="${COLCON_TRACE:-}"
  set +u
  # shellcheck disable=SC1090
  source "$INSTALL_BASE/setup.bash"
  set -u
  source_ros_env
  export ROS_LOG_DIR="$ROS_LOG_DIR_DEFAULT"
}

load_package_env

source_ros_env() {
  set +u
  if [[ -f "/opt/ros/$ROS_DISTRO_DEFAULT/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "/opt/ros/$ROS_DISTRO_DEFAULT/setup.bash"
  fi

  if [[ -f "$ROS_CYCLONE_ENV_FILE" ]]; then
    # shellcheck disable=SC1090
    source "$ROS_CYCLONE_ENV_FILE"
  fi
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$ROS_DOMAIN_ID_DEFAULT}"
  unset ROS_AUTOMATIC_DISCOVERY_RANGE
  set -u
}

source_ros_env

configure_graphics_env() {
  if [[ "${USE_NVIDIA:-0}" == "1" ]]; then
    export __NV_PRIME_RENDER_OFFLOAD=1
    export __GLX_VENDOR_LIBRARY_NAME=nvidia
    export __VK_LAYER_NV_optimus=NVIDIA_only
    unset __EGL_VENDOR_LIBRARY_FILENAMES
  else
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json
    export __GLX_VENDOR_LIBRARY_NAME=mesa
    unset __NV_PRIME_RENDER_OFFLOAD
    unset __VK_LAYER_NV_optimus
  fi
}

cleanup_sim_processes() {
  local patterns=(
    "ros2 launch mobile_robot_sim nav2_slam.launch.py"
    "ros2 launch mobile_robot_sim saved_map_nav.launch.py"
    "ros2 launch mobile_robot_sim gazebo.launch.py"
    "gz sim .*mobile_robot_sim"
    "gz sim server"
    "gz sim -r"
    "ruby .*gz sim"
    "ros_gz_bridge.*parameter_bridge"
    "ros_gz_sim.*create"
    "robot_state_publisher"
    "async_slam_toolbox_node"
    "controller_server"
    "planner_server"
    "smoother_server"
    "behavior_server"
    "bt_navigator"
    "waypoint_follower"
    "lifecycle_manager"
    "lifecycle_manager_localization"
    "amcl"
    "map_server"
    "exploration_manager"
    "robot_hw_bridge.py"
    "global_costmap"
    "local_costmap"
    "cmd_vel_relay.py"
    "rviz2"
  )

  local pattern
  for pattern in "${patterns[@]}"; do
    pkill -INT -f "$pattern" 2>/dev/null || true
  done

  sleep 2

  for pattern in "${patterns[@]}"; do
    pkill -TERM -f "$pattern" 2>/dev/null || true
  done

  sleep 1

  for pattern in "${patterns[@]}"; do
    pkill -KILL -f "$pattern" 2>/dev/null || true
  done
}
