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


def test_release_shell_pins_review_environment_and_stops_before_gh(tmp_path):
    """Run the real entry against a refusing gate: no network/release calls."""
    import os
    import shutil
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    (tmp_path / 'scripts').mkdir()
    (tmp_path / 'tools').mkdir()
    shutil.copy2(root / 'scripts/create_github_release.sh', tmp_path / 'scripts/create_github_release.sh')
    shutil.copy2(root / 'tools/check_release_target.py', tmp_path / 'tools/check_release_target.py')
    gate = tmp_path / 'RELEASE_READINESS_GATE.sh'
    gate.write_text('#!/bin/bash\nprintf "%s" "$SENTRY_REVIEWED_COMMIT" > gate_seen\nexit 77\n')
    gate.chmod(0o755)
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    gh = bindir / 'gh'
    gh.write_text('#!/bin/bash\ntouch gh_was_called\nexit 99\n')
    gh.chmod(0o755)
    def git(*args):
        return subprocess.check_output(['git', '-C', str(tmp_path), *args], text=True).strip()
    git('init', '-q');git('config', 'user.email', 'fixture@example.invalid');git('config', 'user.name', 'Fixture')
    git('add', '.');git('commit', '-qm', 'fixture')
    head = git('rev-parse', 'HEAD')
    result = subprocess.run(['bash', 'scripts/create_github_release.sh', 'HEAD'], cwd=tmp_path,
                            env={**os.environ, 'PATH': str(bindir)+os.pathsep+os.environ['PATH'],
                                 'SENTRY_REVIEWED_COMMIT':'0'*40}, capture_output=True, text=True)
    assert result.returncode == 77, result.stderr
    assert (tmp_path / 'gate_seen').read_text() == head
    assert not (tmp_path / 'gh_was_called').exists()
