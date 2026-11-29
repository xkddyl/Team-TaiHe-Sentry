from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def test_asset_restore_validates_staging_before_formal_root_write():
    script = (ROOT / "scripts/fetch_remote_assets.sh").read_text(
        encoding="utf-8"
    )
    check = script.index(
        '"$ROOT/scripts/check_asset_root.py" \\\n'
        '  --asset-root "$STAGING_ROOT"'
    )
    promote = script.index("scripts/promote_asset_staging.py")
    relocate = script.index('"$ROOT/RELOCATE_PROJECT.sh"')
    prefix = script[:check]
    assert '"$ASSET_ROOT/' not in prefix
    assert check < promote < relocate
