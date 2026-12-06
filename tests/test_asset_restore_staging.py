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


def test_restored_robot_links_survive_asset_root_promotion(tmp_path):
    import os
    import subprocess
    from scripts.promote_asset_staging import promote

    staging = tmp_path / 'external.staging'
    source = staging / 'upstream_sources/sentry-simulation-assets'
    model = source / 'models/original/Sentry/Sentry/urdf/Sentry_fixed_2'
    docs = source / 'docs/historical/mid360'
    model.mkdir(parents=True)
    docs.mkdir(parents=True)
    (model / 'model.usda').write_text('robot generation')
    (docs / 'source.txt').write_text('reviewed source')
    script = (ROOT / 'scripts/fetch_remote_assets.sh').read_text()
    start = script.index('mkdir -p "$STAGING_ROOT/robot"')
    end = script.index('ACTUAL_FIELD_COMMIT=', start)
    subprocess.run(['bash', '-eu', '-c', script[start:end]], check=True,
                   env={**os.environ, 'STAGING_ROOT': str(staging),
                        'ROBOT_SOURCE': str(source)})
    target = tmp_path / 'external'
    promote(staging, target)
    for relative, expected in [('robot/Sentry_fixed_2/model.usda', 'robot generation'),
                               ('robot/mid360_specialist_20261106/source.txt', 'reviewed source')]:
        asset = target / relative
        assert asset.resolve().is_relative_to(target)
        assert asset.read_text() == expected


def test_acceptance_snapshot_is_staged_without_mixing_live_generations(tmp_path):
    import os
    import subprocess
    staging = tmp_path / 'staging'
    staging.mkdir()
    acceptance = tmp_path / 'acceptance'
    (acceptance / 'maps').mkdir(parents=True)
    (acceptance / 'maps/new').write_text('new generation')
    live = tmp_path / 'live'
    (live / 'maps').mkdir(parents=True)
    (live / 'maps/old').write_text('old generation')
    script = (ROOT / 'scripts/fetch_remote_assets.sh').read_text()
    assert '--ignore-existing \\' not in script
    command = 'cp -a "$ACCEPTANCE_TMP" "$STAGING_ROOT/historical_acceptance"'
    assert script.index(command) < script.index('scripts/promote_asset_staging.py')
    subprocess.run(['bash', '-eu', '-c', command], check=True,
                   env={**os.environ, 'ACCEPTANCE_TMP': str(acceptance), 'STAGING_ROOT': str(staging)})
    assert sorted(p.name for p in (live / 'maps').iterdir()) == ['old']
    assert (staging / 'historical_acceptance/maps/new').read_text() == 'new generation'
