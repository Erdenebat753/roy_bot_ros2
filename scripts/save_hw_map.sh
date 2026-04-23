#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"

if [[ $# -lt 1 ]]; then
  echo "Usage: $0 /absolute/path/to/map_base_name_or_yaml" >&2
  exit 1
fi

TARGET_PATH="$1"
if [[ "$TARGET_PATH" == *.yaml ]]; then
  MAP_BASE="${TARGET_PATH%.yaml}"
else
  MAP_BASE="$TARGET_PATH"
fi

MAP_DIR="$(dirname "$MAP_BASE")"
MAP_NAME="$(basename "$MAP_BASE")"
POSE_FILE="${MAP_BASE}.initial_pose.json"

mkdir -p "$MAP_DIR"
source_ros_env

echo "Saving hardware map to: ${MAP_BASE}.yaml/.pgm" >&2
ros2 run nav2_map_server map_saver_cli -f "$MAP_BASE"

python3 - "$POSE_FILE" <<'PY'
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


pose_path = sys.argv[1]
rclpy.init()
node = Node("save_hw_map_pose_capture")
buffer = Buffer()
listener = TransformListener(buffer, node, spin_thread=False)
deadline = time.time() + 8.0
transform = None

try:
    while time.time() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            transform = buffer.lookup_transform("map", "odom", Time())
            break
        except Exception:
            continue

    if transform is None:
        raise RuntimeError("Timed out waiting for transform map -> odom")

    translation = transform.transform.translation
    rotation = transform.transform.rotation
    pose = {
        "frame_id": "map",
        "reference_frame": "odom",
        "x": float(translation.x),
        "y": float(translation.y),
        "z": float(translation.z),
        "yaw": float(quaternion_to_yaw(rotation.x, rotation.y, rotation.z, rotation.w)),
        "note": "Pose of odom origin in map frame captured after mapping. When odom was reset before mapping, this is the robot spawn pose.",
    }
    with open(pose_path, "w", encoding="utf-8") as handle:
        json.dump(pose, handle, indent=2)
        handle.write("\n")
    print(f"Saved initial pose sidecar: {pose_path}")
    print(
        "Initial pose: "
        f"x={pose['x']:.4f}, y={pose['y']:.4f}, z={pose['z']:.4f}, yaw={pose['yaw']:.4f}"
    )
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
PY

echo "Map and initial pose saved for spawn point: ${MAP_NAME}" >&2
