#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$ROOT"
: "${1:?Provide a new output directory}"
: "${2:?Provide a new report path outside that output directory}"
ISAAC_PYTHON="${ISAAC_PYTHON:-/home/xkddyl/RoboMaster/toolchains/isaac601_lab_beta2p1/env/bin/python}"
exec "$ISAAC_PYTHON" scripts/derive_portable_usd.py \
 --entry "$ROOT/scenes/Sentry_V015_3_RMUL2027_3V3.usda" \
 --output "$1" --report "$2" \
 --allowed-root "$ROOT" \
 --allowed-root /home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2 \
 --allowed-root /home/xkddyl/RmNature/project/RMUL2027_IsaacSim_PreRL_Starter/RMUL2027_IsaacSim_PreRL
