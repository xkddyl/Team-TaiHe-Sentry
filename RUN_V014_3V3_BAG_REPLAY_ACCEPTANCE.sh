#!/usr/bin/env bash
set -euo pipefail

ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
v014_source_ros_env
v014_source_workspace

BAG="${1:-$ROOT/bags/v014_3v3_projection_20261126_193204}"
DOMAIN_ID="${V014_REPLAY_DOMAIN_ID:-58}"
RATE="${V014_REPLAY_RATE:-2.0}"

[[ "$DOMAIN_ID" != "57" && "$DOMAIN_ID" != "0" ]] || {
  v014_error "Replay domain must be isolated from the live ROS domain"
  exit 2
}

export ROS_DOMAIN_ID="$DOMAIN_ID"
exec python3 "$ROOT/tools/run_v014_3v3_bag_replay_acceptance.py" \
  --bag "$BAG" \
  --domain-id "$DOMAIN_ID" \
  --rate "$RATE"
