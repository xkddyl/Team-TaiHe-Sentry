"""Reject release targets differing from the commit checked by the local gate."""
import argparse
import subprocess
from pathlib import Path


def check_target(root, target, tag):
    def git(*args):
        return subprocess.check_output(['git', '-C', str(root), *args], text=True).strip()
    head = git('rev-parse', '--verify', 'HEAD^{commit}')
    resolved = git('rev-parse', '--verify', '--end-of-options', target + '^{commit}')
    if resolved != head:
        raise ValueError('release target differs from reviewed working HEAD')
    exists = subprocess.run(['git', '-C', str(root), 'show-ref', '--verify', '--quiet', 'refs/tags/' + tag]).returncode
    if exists == 0 and git('rev-parse', '--verify', 'refs/tags/' + tag + '^{commit}') != head:
        raise ValueError('existing release tag differs from reviewed working HEAD')
    if git('status', '--porcelain', '--untracked-files=no'):
        raise ValueError('tracked worktree changes are not covered by commit review')
    return head

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target')
    parser.add_argument('tag')
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1])
    args = parser.parse_args()
    try:
        print(check_target(args.root, args.target, args.tag))
    except (ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, str(error) + '\n')
