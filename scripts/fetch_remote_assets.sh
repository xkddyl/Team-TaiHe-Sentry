#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ASSET_ROOT="${SENTRY_ASSET_ROOT:-$ROOT/assets/external}"
PROJECT_REPO="${SENTRY_GITHUB_REPO:-xkddyl/Team-TaiHe-Sentry}"
RELEASE_TAG="${SENTRY_RELEASE_TAG:-v015.3-handoff.2}"
FIELD_REPO="hxyulin/rm-map-tools"
FIELD_TAG="rm2027-assets-20261015"
FIELD_COMMIT="${SENTRY_FIELD_COMMIT:-03097d5301078d0c69e93ebc3e4e282be9e053b6}"
ROBOT_ASSET_REPO="xkddyl/sentry-simulation-assets"
ROBOT_ASSET_COMMIT="${SENTRY_ROBOT_ASSET_COMMIT:-ea9258e321f6162dd3c1d7a5d9f48877c4742ec5}"
DOWNLOAD_DIR="${SENTRY_RELEASE_CACHE:-$ROOT/manifests/release_downloads}"

mkdir -p "$(dirname "$ASSET_ROOT")" "$DOWNLOAD_DIR"
STAGING_ROOT="$(mktemp -d "${ASSET_ROOT}.staging.XXXXXXXX")"
ASSET_CHECK_RESULT="$(dirname "$ASSET_ROOT")/.$(basename "$ASSET_ROOT")-check-$$.json"
PROMOTION_RESULT="$(dirname "$ASSET_ROOT")/.$(basename "$ASSET_ROOT")-promotion-$$.json"
ASSET_LINK="$ROOT/assets/external"
mkdir -p "$ROOT/assets"

retry() {
  local attempt
  for attempt in 1 2 3; do
    if "$@"; then
      return 0
    fi
    sleep $((attempt * 3))
  done
  return 1
}

if [[ -f "$DOWNLOAD_DIR/REMOTE_RELEASE_SHA256SUMS.txt" ]] \
  && (cd "$DOWNLOAD_DIR" && sha256sum -c REMOTE_RELEASE_SHA256SUMS.txt >/dev/null 2>&1); then
  echo "Using verified remote Release cache at $DOWNLOAD_DIR"
  (
    cd "$DOWNLOAD_DIR"
    sha256sum -c REMOTE_RELEASE_SHA256SUMS.txt
  )
else
  retry gh release download "$RELEASE_TAG" \
    --repo "$PROJECT_REPO" \
    --dir "$DOWNLOAD_DIR" \
    --pattern 'SENTRY_V015_3_ROBOT_RUNTIME_ASSETS.tar.zst' \
    --pattern 'SENTRY_V015_3_OPENCALIB_COMPAT.tar.zst' \
    --pattern 'SENTRY_V015_3_ACCEPTANCE.tar.zst' \
    --pattern 'SENTRY_V015_3_PORTABLE.tar.zst' \
    --pattern 'SENTRY_HISTORY_V013_V015_3.tar.zst' \
    --pattern 'SENTRY_V015_3_RUNTIME_LOGS_ARCHIVE.tar.zst' \
    --pattern 'REMOTE_RELEASE_SHA256SUMS.txt' \
    --clobber
  (
    cd "$DOWNLOAD_DIR"
    sha256sum -c REMOTE_RELEASE_SHA256SUMS.txt
  )
fi

ROBOT_TMP="$DOWNLOAD_DIR/robot_extract_$$"
OPENCALIB_TMP="$DOWNLOAD_DIR/opencalib_extract_$$"
mkdir -p "$ROBOT_TMP" "$OPENCALIB_TMP"
tar --zstd -xf \
  "$DOWNLOAD_DIR/SENTRY_V015_3_ROBOT_RUNTIME_ASSETS.tar.zst" \
  -C "$ROBOT_TMP" --strip-components=1
tar --zstd -xf \
  "$DOWNLOAD_DIR/SENTRY_V015_3_OPENCALIB_COMPAT.tar.zst" \
  -C "$OPENCALIB_TMP" --strip-components=1
rsync -a "$ROBOT_TMP/upstream/" "$STAGING_ROOT/upstream/"
cp -a "$ROBOT_TMP/RUNTIME_REFERENCE_AUDIT.json" \
  "$STAGING_ROOT/upstream/RUNTIME_REFERENCE_AUDIT.json"
rsync -a "$OPENCALIB_TMP/opencalib/" "$STAGING_ROOT/opencalib/"
cp -a "$OPENCALIB_TMP/LICENSE-Apache-2.0" \
  "$STAGING_ROOT/opencalib/LICENSE-Apache-2.0"

ROBOT_SOURCE="$STAGING_ROOT/upstream_sources/sentry-simulation-assets"
if [[ ! -d "$ROBOT_SOURCE/.git" ]]; then
  git lfs install --local
  retry env GIT_LFS_SKIP_SMUDGE=1 git clone \
    "https://github.com/$ROBOT_ASSET_REPO.git" \
    "$ROBOT_SOURCE"
fi
if [[ -n "$(git -C "$ROBOT_SOURCE" status --porcelain)" ]]; then
  echo "Refusing dirty robot asset source: $ROBOT_SOURCE" >&2
  exit 6
fi
retry git -C "$ROBOT_SOURCE" fetch origin "$ROBOT_ASSET_COMMIT"
git -C "$ROBOT_SOURCE" checkout --detach "$ROBOT_ASSET_COMMIT"
retry git -C "$ROBOT_SOURCE" lfs pull
git -C "$ROBOT_SOURCE" lfs fsck
mkdir -p "$STAGING_ROOT/robot"
# Relative links remain inside the same asset generation after atomic promotion.
ln -sfn \
  "../upstream_sources/sentry-simulation-assets/models/original/Sentry/Sentry/urdf/Sentry_fixed_2" \
  "$STAGING_ROOT/robot/Sentry_fixed_2"
ln -sfn \
  "../upstream_sources/sentry-simulation-assets/docs/historical/mid360" \
  "$STAGING_ROOT/robot/mid360_specialist_20261106"

ACTUAL_FIELD_COMMIT="$(
  git ls-remote "https://github.com/$FIELD_REPO.git" \
    "refs/tags/$FIELD_TAG" | awk '{print $1}'
)"
if [[ "$ACTUAL_FIELD_COMMIT" != "$FIELD_COMMIT" ]]; then
  echo "Official field tag commit mismatch: $ACTUAL_FIELD_COMMIT" >&2
  exit 7
fi
if [[ -f "$DOWNLOAD_DIR/rm2027-simulators.zip" ]] \
  && [[ -f "$DOWNLOAD_DIR/SHA256SUMS.txt" ]] \
  && grep 'rm2027-simulators.zip' "$DOWNLOAD_DIR/SHA256SUMS.txt" \
    | (cd "$DOWNLOAD_DIR" && sha256sum -c - >/dev/null 2>&1); then
  echo "Using verified official field cache at $DOWNLOAD_DIR"
else
  retry gh release download "$FIELD_TAG" \
    --repo "$FIELD_REPO" \
    --dir "$DOWNLOAD_DIR" \
    --pattern 'rm2027-simulators.zip' \
    --pattern 'SHA256SUMS.txt' \
    --clobber
fi
grep 'rm2027-simulators.zip' "$DOWNLOAD_DIR/SHA256SUMS.txt" \
  | (cd "$DOWNLOAD_DIR" && sha256sum -c -)

FIELD_TMP="$DOWNLOAD_DIR/field_extract"
FIELD_TMP="${FIELD_TMP}_$$"
mkdir -p "$FIELD_TMP"
unzip -q "$DOWNLOAD_DIR/rm2027-simulators.zip" \
  'rmul2027-3v3/*' -d "$FIELD_TMP"
mkdir -p "$STAGING_ROOT/field/raw/simulators" \
  "$STAGING_ROOT/field/scenes"
cp -a "$FIELD_TMP/rmul2027-3v3" \
  "$STAGING_ROOT/field/raw/simulators/rmul2027-3v3"
cp -a "$ROOT/assets/field/rmul2027_arena.usda" \
  "$STAGING_ROOT/field/scenes/rmul2027_arena.usda"
# The official arena layer resolves its model as scenes/raw/... relative to
# its own layer. Provide that layout without duplicating the 200 MB asset.
ln -sfn ../raw "$STAGING_ROOT/field/scenes/raw"

ACCEPTANCE_TMP="$DOWNLOAD_DIR/acceptance_extract_$$"
mkdir -p "$ACCEPTANCE_TMP"
tar --zstd -xf \
  "$DOWNLOAD_DIR/SENTRY_V015_3_ACCEPTANCE.tar.zst" \
  -C "$ACCEPTANCE_TMP" --strip-components=1

# Preserve the acceptance archive as one generation before atomic promotion.
cp -a "$ACCEPTANCE_TMP" "$STAGING_ROOT/historical_acceptance"

"$ROOT/scripts/check_asset_root.py" \
  --asset-root "$STAGING_ROOT" \
  --output "$ASSET_CHECK_RESULT"

python3 "$ROOT/scripts/promote_asset_staging.py" \
  --staging "$STAGING_ROOT" \
  --target "$ASSET_ROOT" \
  --output "$PROMOTION_RESULT"

if [[ "$ASSET_ROOT" != "$ASSET_LINK" ]]; then
  if [[ -L "$ASSET_LINK" ]]; then
    ln -sfn "$ASSET_ROOT" "$ASSET_LINK"
  elif [[ -e "$ASSET_LINK" ]]; then
    echo "Refusing to replace non-symlink $ASSET_LINK" >&2
    exit 3
  else
    ln -s "$ASSET_ROOT" "$ASSET_LINK"
  fi
fi

# Historical acceptance files stay inside their own versioned snapshot.
# Never merge them into live maps/calibration with --ignore-existing: that can
# combine unrelated generations while appearing to restore successfully.

"$ROOT/RELOCATE_PROJECT.sh" "$ROOT" "$ASSET_ROOT"

cat > "$ROOT/config/paths.local.yaml" <<PATHS
project_root: $ROOT
asset_root: $ASSET_ROOT
isaac_sim_root: ${ISAAC_SIM_ROOT:-/opt/isaac-sim}
robot_asset_root: $ASSET_ROOT/robot
upstream_asset_root: $ASSET_ROOT/upstream
field_asset_root: $ASSET_ROOT/field
opencalib_asset_root: $ASSET_ROOT/opencalib
release_tag: $RELEASE_TAG
project_repository: $PROJECT_REPO
PATHS
cat > "$ROOT/.env" <<ENV
SENTRY_PROJECT_ROOT=$ROOT
SENTRY_ASSET_ROOT=$ASSET_ROOT
ISAAC_SIM_ROOT=${ISAAC_SIM_ROOT:-/opt/isaac-sim}
ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-57}
RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
SENTRY_GITHUB_REPO=$PROJECT_REPO
SENTRY_RELEASE_TAG=$RELEASE_TAG
SENTRY_HARDWARE_DOCS_ROOT=${SENTRY_HARDWARE_DOCS_ROOT:-NOT_AVAILABLE}
ENV
chmod 600 "$ROOT/.env"

"$ROOT/scripts/check_asset_root.py" \
  --output "$ROOT/manifests/ASSET_ROOT_CHECK.json"
echo "Remote assets restored to $ASSET_ROOT; acceptance snapshot: $ASSET_ROOT/historical_acceptance (not merged into live maps)"
echo "Run ./SETUP_ENVIRONMENT.sh to rebuild ROS 2."
