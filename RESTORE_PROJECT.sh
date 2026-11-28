#!/usr/bin/env bash
set -euo pipefail

PROJECT_REPO="${SENTRY_GITHUB_REPO:-https://github.com/xkddyl/Team-TaiHe-Sentry.git}"
TARGET="${1:-}"
ASSET_ROOT="${2:-${SENTRY_ASSET_ROOT:-}}"
if [[ -z "$TARGET" ]]; then
  echo "Usage: RESTORE_PROJECT.sh TARGET_DIRECTORY [ASSET_ROOT]" >&2
  exit 2
fi
if [[ -e "$TARGET" && -n "$(find "$TARGET" -mindepth 1 -maxdepth 1 -print -quit 2>/dev/null)" ]]; then
  echo "Refusing to overwrite non-empty target: $TARGET" >&2
  exit 3
fi
mkdir -p "$TARGET"
git clone "$PROJECT_REPO" "$TARGET"
if [[ -z "$ASSET_ROOT" ]]; then
  ASSET_ROOT="$TARGET/../SENTRY_V015_3_ASSETS"
fi
export SENTRY_ASSET_ROOT="$ASSET_ROOT"
cd "$TARGET"
./BOOTSTRAP.sh --download-assets
echo "Restored project to $TARGET"
