#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
RUN_SAVED_MAP_NAV="$SCRIPT_DIR/run_saved_map_nav.sh"

BACKEND_DB_PATH="${ROBOT_BACKEND_DB_PATH:-/home/erdenebat/Desktop/robot_backend/data/robot_backend.db}"
MODE="${ROBOT_RUNTIME_MODE:-saved_map}"

resolve_active_map_path() {
  python3 - "$BACKEND_DB_PATH" <<'PY'
import sqlite3
import sys

db_path = sys.argv[1]
conn = sqlite3.connect(db_path)
conn.row_factory = sqlite3.Row
try:
    row = conn.execute(
        """
        SELECT m.yaml_path
        FROM settings s
        JOIN maps m ON m.id = CAST(s.value AS INTEGER)
        WHERE s.key = 'active_map_id'
        """
    ).fetchone()
    if row and row["yaml_path"]:
        print(row["yaml_path"])
finally:
    conn.close()
PY
}

usage() {
  echo "Usage: $0 [saved_map launch args...]" >&2
  echo "Default behavior: read active map from backend DB and start saved-map navigation." >&2
  exit 1
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
fi

if [[ "$MODE" != "saved_map" ]]; then
  echo "Unsupported ROBOT_RUNTIME_MODE: $MODE" >&2
  exit 1
fi

if [[ ! -x "$RUN_SAVED_MAP_NAV" ]]; then
  echo "Missing helper script: $RUN_SAVED_MAP_NAV" >&2
  exit 1
fi

ACTIVE_MAP_PATH="$(resolve_active_map_path)"
if [[ -z "$ACTIVE_MAP_PATH" ]]; then
  echo "No active map configured in backend DB: $BACKEND_DB_PATH" >&2
  exit 1
fi

exec "$RUN_SAVED_MAP_NAV" "$ACTIVE_MAP_PATH" "$@"
