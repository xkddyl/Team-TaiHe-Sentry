#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$ROOT/tools/v014_common.sh"
v014_source_ros_env
v014_source_workspace
exec python3 "$ROOT/tools/test_v015_map_reload_relocalization.py" --wait 20

