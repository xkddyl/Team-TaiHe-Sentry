#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

download_assets=0
build=1
while (( $# )); do
  case "$1" in
    --download-assets) download_assets=1 ;;
    --skip-build) build=0 ;;
    -h|--help)
      cat <<'EOF'
Usage: ./BOOTSTRAP.sh [--download-assets] [--skip-build]

SENTRY_ASSET_ROOT controls the downloaded asset location.
ISAAC_SIM_ROOT points to an existing compatible Isaac Sim installation.
EOF
      exit 0
      ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
  shift
done

if [[ -z "${ISAAC_SIM_ROOT:-}" ]]; then
  for candidate in \
    "$HOME/isaacsim" \
    "$HOME/IsaacSim" \
    "/opt/isaac-sim" \
    "/home/xkddyl/RoboMaster/toolchains/isaac601_lab_beta2p1"
  do
    if [[ -x "$candidate/env/bin/isaacsim" ]] \
      || [[ -x "$candidate/isaac-sim.sh" ]]; then
      export ISAAC_SIM_ROOT="$candidate"
      break
    fi
  done
fi

"$ROOT/CHECK_ENVIRONMENT.sh" --pre-bootstrap

if (( download_assets )); then
  "$ROOT/scripts/fetch_remote_assets.sh"
else
  echo "Asset download not requested."
  echo "Set SENTRY_ASSET_ROOT and run with --download-assets on a new computer."
fi

if (( build )); then
  "$ROOT/SETUP_ENVIRONMENT.sh"
fi

"$ROOT/CHECK_PROJECT_STATE.sh"
echo "Bootstrap complete. Read project_memory/NEXT_ACTION.md before development."
