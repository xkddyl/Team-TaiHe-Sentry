#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
source tools/v014_common.sh
v014_source_ros_env
v014_source_workspace
python3 tools/run_v015_mapping_route.py
python3 tools/run_v015_evaluation.py --duration 30 --max-delta 0.20

