#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
export LD_LIBRARY_PATH=/usr/local/lib:${LD_LIBRARY_PATH:-}
source /home/pi5/ros2_ws/install/setup.bash

PI5_SENSOR_PREFIX=/home/pi5/ros2_ws/install/pi5_sensor_bringup
if [[ -d "$PI5_SENSOR_PREFIX" ]]; then
  export AMENT_PREFIX_PATH="$PI5_SENSOR_PREFIX:${AMENT_PREFIX_PATH:-}"
  export COLCON_PREFIX_PATH="$PI5_SENSOR_PREFIX:${COLCON_PREFIX_PATH:-}"
  if [[ -f "$PI5_SENSOR_PREFIX/share/pi5_sensor_bringup/package.bash" ]]; then
    source "$PI5_SENSOR_PREFIX/share/pi5_sensor_bringup/package.bash"
  fi
fi

if [[ -f "$HOME/ros2_cyclone_env.sh" ]]; then
  source "$HOME/ros2_cyclone_env.sh"
fi

exec ros2 run pi5_sensor_bringup person_follow_controller "$@"
