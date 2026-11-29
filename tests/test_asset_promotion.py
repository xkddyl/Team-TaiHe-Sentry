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
