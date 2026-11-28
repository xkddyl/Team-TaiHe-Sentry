#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$ROOT/tools/v014_common.sh"
v014_source_ros_env
v014_source_workspace
python3 "$ROOT/tools/run_v015_evaluation.py" --duration "${1:-30}"

