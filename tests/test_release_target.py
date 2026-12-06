import subprocess
import pytest
from tools.check_release_target import check_target


def test_release_target_and_existing_tag_are_bound(tmp_path):
    def git(*args):
        return subprocess.check_output(['git', '-C', str(tmp_path), *args], text=True).strip()
    git('init', '-q')
    git('config', 'user.email', 'fixture@example.invalid')
    git('config', 'user.name', 'Fixture')
    git('commit', '--allow-empty', '-qm', 'first')
    old = git('rev-parse', 'HEAD')
    git('tag', 'old')
    git('commit', '--allow-empty', '-qm', 'second')
    head = git('rev-parse', 'HEAD')
    assert check_target(tmp_path, 'HEAD', 'new') == head
    with pytest.raises(ValueError, match='target differs'):
        check_target(tmp_path, old, 'new')
    with pytest.raises(ValueError, match='tag differs'):
        check_target(tmp_path, 'HEAD', 'old')
    (tmp_path / 'tracked').write_text('changed')
    git('add', 'tracked')
    with pytest.raises(ValueError, match='worktree changes'):
        check_target(tmp_path, 'HEAD', 'new')
