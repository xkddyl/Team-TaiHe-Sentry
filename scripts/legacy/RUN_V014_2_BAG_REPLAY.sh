#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
v014_source_ros_env
v014_source_workspace
export ROS_DOMAIN_ID="${V014_REPLAY_DOMAIN_ID:-58}"
exec python3 tools/run_v014_1_bag_replay_acceptance.py \
  --domain-id "$ROS_DOMAIN_ID" \
  --rate "${V014_REPLAY_RATE:-4.0}" \
  "$@"
