#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
GATE_RUN_DIR="${SENTRY_RELEASE_GATE_RUN_DIR:-$ROOT/runs/release_gate/$(date -u +%Y%m%dT%H%M%SZ)-$$}"
if [[ -e "$GATE_RUN_DIR" ]]; then
  echo "Refusing to overwrite release-gate evidence: $GATE_RUN_DIR" >&2
  exit 3
fi
mkdir -p "$(dirname "$GATE_RUN_DIR")"
mkdir "$GATE_RUN_DIR"
python3 scripts/check_dependency_layers.py \
  --output "$GATE_RUN_DIR/DEPENDENCY_LAYER_CHECK.json"
python3 scripts/check_asset_root.py \
  --output "$GATE_RUN_DIR/ASSET_ROOT_CHECK.json"
REVIEWED_COMMIT="${SENTRY_REVIEWED_COMMIT:-$(git rev-parse HEAD)}"
python3 scripts/check_human_review_gate.py \
  --reviewed-commit "$REVIEWED_COMMIT" \
  --output "$GATE_RUN_DIR/HUMAN_REVIEW_GATE.json"
python3 scripts/audit_portable_paths.py
