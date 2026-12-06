#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO="xkddyl/Team-TaiHe-Sentry"
TAG="${SENTRY_RELEASE_TAG:-v015.3-handoff.2}"
TARGET="${1:-main}"
cd "$ROOT"

TARGET_SHA="$(python3 "$ROOT/tools/check_release_target.py" "$TARGET" "$TAG")"
SENTRY_REVIEWED_COMMIT="$TARGET_SHA" "$ROOT/RELEASE_READINESS_GATE.sh"

if gh release view "$TAG" --repo "$REPO" >/dev/null 2>&1; then
  echo "Release already exists: $TAG" >&2
  exit 3
fi

if ! TAG="$TAG" python3 - <<'PY'
import json
import os
from pathlib import Path

manifest = json.loads(Path("RELEASE_MANIFEST.json").read_text())
assets = manifest.get("assets", {})
ok = (
    manifest.get("tag") == os.environ["TAG"]
    and len(assets) == 6
    and all(Path(row["local_path"]).is_file() for row in assets.values())
)
raise SystemExit(0 if ok else 1)
PY
then
  python3 tools/build_release_manifest.py
fi
if git rev-parse --verify --quiet "refs/tags/$TAG" >/dev/null; then
  tag_args=(--verify-tag)
else
  tag_args=(--target "$TARGET_SHA")
fi
gh release create "$TAG" \
  --repo "$REPO" \
  "${tag_args[@]}" \
  --prerelease \
  --title "V015.3 Development Handoff - Partial Acceptance" \
  --notes-file docs/history/root_handoff/RELEASE_NOTES.md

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
  > docs/history/root_handoff/GITHUB_RELEASE_RESPONSE.json
python3 tools/finalize_github_release.py
