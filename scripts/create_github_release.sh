#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO="xkddyl/Team-TaiHe-Sentry"
TAG="v015.3-handoff.1"
TARGET="${1:-main}"
cd "$ROOT"

if gh release view "$TAG" --repo "$REPO" >/dev/null 2>&1; then
  echo "Release already exists: $TAG" >&2
  exit 3
fi

python3 tools/build_release_manifest.py
gh release create "$TAG" \
  --repo "$REPO" \
  --target "$TARGET" \
  --prerelease \
  --title "V015.3 Development Handoff - Partial Acceptance" \
  --notes-file RELEASE_NOTES.md

mapfile -t ASSETS < <(
  python3 - <<'PY'
import json
from pathlib import Path
manifest=json.loads(Path('RELEASE_MANIFEST.json').read_text())
for row in manifest['assets'].values():
    print(row['local_path'])
print(Path('REMOTE_RELEASE_SHA256SUMS.txt').resolve())
PY
)
for asset in "${ASSETS[@]}"; do
  gh release upload "$TAG" "$asset" --repo "$REPO"
done

gh release view "$TAG" --repo "$REPO" \
  --json tagName,isDraft,isPrerelease,url,assets \
  > GITHUB_RELEASE_RESPONSE.json
python3 tools/finalize_github_release.py
