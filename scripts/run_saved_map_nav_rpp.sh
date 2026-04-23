#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RPP_PARAMS="$(cd "$SCRIPT_DIR/../config" && pwd)/nav2_params_rpp.yaml"

if [[ ! -f "$RPP_PARAMS" ]]; then
  echo "RPP params not found: $RPP_PARAMS" >&2
  exit 1
fi

"$SCRIPT_DIR/run_saved_map_nav.sh" "$@" params_file:="$RPP_PARAMS"
