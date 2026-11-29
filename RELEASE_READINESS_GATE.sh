#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
python3 scripts/check_dependency_layers.py
python3 scripts/check_asset_root.py
python3 scripts/check_human_review_gate.py
python3 scripts/audit_portable_paths.py
