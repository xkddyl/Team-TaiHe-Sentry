from pathlib import Path

import pytest

from scripts.promote_asset_staging import promote


def test_asset_promotion_is_atomic_and_preserves_previous_root(tmp_path):
    target = tmp_path / "external"
    target.mkdir()
    (target / "version.txt").write_text("old\n", encoding="utf-8")
    staging = tmp_path / ".external.staging"
    staging.mkdir()
    (staging / "version.txt").write_text("new\n", encoding="utf-8")
    result = promote(staging, target)
    assert result["status"] == "PROMOTED_WITH_BACKUP"
    assert (target / "version.txt").read_text(encoding="utf-8") == "new\n"
    backup = Path(result["backup"])
    assert (backup / "version.txt").read_text(encoding="utf-8") == "old\n"


def test_asset_promotion_failure_leaves_existing_target_untouched(tmp_path):
    target = tmp_path / "external"
    target.mkdir()
    (target / "version.txt").write_text("old\n", encoding="utf-8")
    staging = tmp_path / ".external.staging"
    staging.mkdir()
    (staging / "version.txt").write_text("new\n", encoding="utf-8")

    def fail_exchange(_left, _right):
        raise OSError("injected promotion failure")

    with pytest.raises(OSError, match="injected"):
        promote(staging, target, exchange=fail_exchange)
    assert (target / "version.txt").read_text(encoding="utf-8") == "old\n"
    assert (staging / "version.txt").read_text(encoding="utf-8") == "new\n"


def test_failed_exchange_is_not_retried_as_rollback(tmp_path, monkeypatch):
    import scripts.promote_asset_staging as module

    target = tmp_path / 'external'
    staging = tmp_path / 'staging'
    target.mkdir()
    staging.mkdir()
    (target / 'version').write_text('old')
    (staging / 'version').write_text('new')
    real_exchange = module.exchange_directories
    calls = []

    def fail_once(left, right):
        calls.append((left, right))
        if len(calls) == 1:
            raise OSError('transient exchange failure')
        real_exchange(left, right)

    monkeypatch.setattr(module, 'exchange_directories', fail_once)
    with pytest.raises(OSError, match='transient'):
        promote(staging, target, exchange=fail_once)
    assert (target / 'version').read_text() == 'old'
    assert (staging / 'version').read_text() == 'new'
    assert len(calls) == 1


def test_backup_failure_rolls_back_completed_exchange(tmp_path, monkeypatch):
    import scripts.promote_asset_staging as module

    target = tmp_path / 'external'
    staging = tmp_path / 'staging'
    target.mkdir()
    staging.mkdir()
    (target / 'version').write_text('old')
    (staging / 'version').write_text('new')

    def fail_backup(*args):
        raise OSError('backup failure')

    monkeypatch.setattr(module.os, 'replace', fail_backup)
    with pytest.raises(OSError, match='backup failure'):
        promote(staging, target)
    assert (target / 'version').read_text() == 'old'
    assert (staging / 'version').read_text() == 'new'


def test_asset_promotion_rejects_identical_roots(tmp_path):
    target = tmp_path / 'external'
    target.mkdir()
    (target / 'version').write_text('old')
    with pytest.raises(ValueError, match='distinct'):
        promote(target, target)
    assert (target / 'version').read_text() == 'old'
