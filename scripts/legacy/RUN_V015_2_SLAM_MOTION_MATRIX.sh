#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$ROOT/tools/v015_3_common.sh"
v0152_source_ros
cd "$ROOT"
mode="$(python3 -c 'import json; print(json.load(open("runtime/mode.json"))["mode"])' 2>/dev/null || echo none)"
[[ "$mode" == "mapping" ]] || {
  echo "SLAM motion matrix requires HEADLESS_MAPPING (current=$mode)" >&2
  exit 2
}
python3 tools/run_v015_2_slam_motion_matrix.py
