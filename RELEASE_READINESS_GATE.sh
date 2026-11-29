#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
python3 scripts/check_dependency_layers.py
python3 scripts/check_asset_root.py
REVIEWED_COMMIT="${SENTRY_REVIEWED_COMMIT:-$(git rev-parse HEAD)}"
python3 scripts/check_human_review_gate.py \
  --reviewed-commit "$REVIEWED_COMMIT"
python3 scripts/audit_portable_paths.py
