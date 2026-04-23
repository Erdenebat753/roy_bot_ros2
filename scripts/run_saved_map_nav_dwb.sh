#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DWB_PARAMS="$(cd "$SCRIPT_DIR/../config" && pwd)/nav2_params.yaml"

if [[ ! -f "$DWB_PARAMS" ]]; then
  echo "DWB params not found: $DWB_PARAMS" >&2
  exit 1
fi

"$SCRIPT_DIR/run_saved_map_nav.sh" "$@" params_file:="$DWB_PARAMS"
