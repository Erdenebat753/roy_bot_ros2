#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"
RUNNER="$SCRIPT_DIR/run_robot_hw.sh"

if [[ ! -x "$RUNNER" ]]; then
  echo "Missing helper script: $RUNNER" >&2
  exit 1
fi

exec "$RUNNER" use_rviz:=true "$@"
