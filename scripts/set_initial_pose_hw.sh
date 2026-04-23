#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"

if [[ $# -lt 3 ]]; then
  echo "Usage: $0 <x_m> <y_m> <yaw_rad>" >&2
  echo "Example: $0 0.0 0.0 1.57" >&2
  exit 1
fi

X="$1"
Y="$2"
YAW="$3"

source_ros_env

read -r Z QW <<EOF
$(python3 - "$YAW" <<'PY'
import math
import sys

yaw = float(sys.argv[1])
print(f"{math.sin(yaw / 2.0)} {math.cos(yaw / 2.0)}")
PY
)
EOF

ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{
  header: {frame_id: map},
  pose: {
    pose: {
      position: {x: ${X}, y: ${Y}, z: 0.0},
      orientation: {x: 0.0, y: 0.0, z: ${Z}, w: ${QW}}
    },
    covariance: [
      0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.0, 0.0, 0.0, 0.0, 0.0685
    ]
  }
}"
