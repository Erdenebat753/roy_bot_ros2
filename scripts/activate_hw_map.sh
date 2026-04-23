#!/usr/bin/env bash

set -euo pipefail

BACKEND_DB_PATH="${ROBOT_BACKEND_DB_PATH:-/home/erdenebat/Desktop/robot_backend/data/robot_backend.db}"

if [[ $# -lt 1 ]]; then
  echo "Usage: $0 /absolute/path/to/map_base_name_or_yaml" >&2
  exit 1
fi

TARGET_PATH="$1"
if [[ "$TARGET_PATH" == *.yaml ]]; then
  YAML_PATH="$TARGET_PATH"
  MAP_BASE="${TARGET_PATH%.yaml}"
else
  YAML_PATH="${TARGET_PATH}.yaml"
  MAP_BASE="$TARGET_PATH"
fi

IMAGE_PATH="${MAP_BASE}.pgm"
POSE_PATH="${MAP_BASE}.initial_pose.json"
MAP_NAME="$(basename "$MAP_BASE")"

if [[ ! -f "$YAML_PATH" ]]; then
  echo "Map yaml not found: $YAML_PATH" >&2
  exit 1
fi

python3 - "$BACKEND_DB_PATH" "$MAP_NAME" "$YAML_PATH" "$IMAGE_PATH" "$POSE_PATH" <<'PY'
import datetime as dt
import sqlite3
import sys
from pathlib import Path

db_path = Path(sys.argv[1])
map_name = sys.argv[2]
yaml_path = sys.argv[3]
image_path = sys.argv[4]
pose_path = sys.argv[5]

now = dt.datetime.now(dt.timezone.utc).replace(microsecond=0).isoformat().replace("+00:00", "Z")
conn = sqlite3.connect(db_path)
conn.row_factory = sqlite3.Row

try:
    existing = conn.execute(
        "SELECT * FROM maps WHERE lower(name) = lower(?) OR yaml_path = ? ORDER BY id LIMIT 1",
        (map_name, yaml_path),
    ).fetchone()

    if existing:
        map_id = int(existing["id"])
        description = existing["description"] or "manual hardware mapping map"
        conn.execute(
            """
            UPDATE maps
            SET name = ?, yaml_path = ?, image_path = ?, description = ?
            WHERE id = ?
            """,
            (map_name, yaml_path, image_path if Path(image_path).exists() else None, description, map_id),
        )
    else:
        description = "manual hardware mapping map"
        cur = conn.execute(
            """
            INSERT INTO maps (name, yaml_path, image_path, description, created_at, is_active)
            VALUES (?, ?, ?, ?, ?, 0)
            """,
            (map_name, yaml_path, image_path if Path(image_path).exists() else None, description, now),
        )
        map_id = int(cur.lastrowid)

    row = conn.execute("SELECT value FROM settings WHERE key = 'active_map_id'").fetchone()
    if row:
        conn.execute(
            "UPDATE settings SET value = ?, updated_at = ? WHERE key = 'active_map_id'",
            (str(map_id), now),
        )
    else:
        conn.execute(
            "INSERT INTO settings (key, value, updated_at) VALUES (?, ?, ?)",
            ("active_map_id", str(map_id), now),
        )

    conn.execute("UPDATE maps SET is_active = 0")
    conn.execute("UPDATE maps SET is_active = 1 WHERE id = ?", (map_id,))
    conn.commit()

    print(f"Active map set: id={map_id}, name={map_name}")
    print(f"yaml: {yaml_path}")
    if Path(image_path).exists():
        print(f"image: {image_path}")
    else:
        print("image: <missing>")
    if Path(pose_path).exists():
        print(f"initial_pose: {pose_path}")
    else:
        print("initial_pose: <missing>")
        print("warning: no .initial_pose.json found; run_robot_hw.sh will fall back to manual/other localization.")
finally:
    conn.close()
PY
