"""Verify and restore a checkpoint into a NEW directory, never live assets."""
import argparse
import ctypes
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import subprocess
import tarfile
import tempfile


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def relative_name(name):
    p = PurePosixPath(name)
    if not name or p.is_absolute() or '..' in p.parts or '\\' in name:
        raise ValueError('unsafe archive/checksum path')
    return p


def verify_package(package):
    sums = package / 'SHA256SUMS'
    expected = {}
    for line in sums.read_text().splitlines():
        digest, name = line.split('  ', 1)
        relative_name(name)
        if name in expected or not re.fullmatch('[0-9a-f]{64}', digest):
            raise ValueError('invalid or duplicate checksum entry')
        expected[name] = digest
    actual = {p.relative_to(package).as_posix() for p in package.rglob('*') if p.is_file() and p != sums}
    if actual != set(expected):
        raise ValueError('archive inventory differs from checksum inventory')
    for name, digest in expected.items():
        if sha256(package / name) != digest:
            raise ValueError('checksum mismatch: ' + name)
    manifest = json.loads((package / 'MANIFEST.json').read_text())
    if not re.fullmatch('[0-9a-f]{40}', manifest.get('source_sha', '')):
        raise ValueError('missing full source commit')
    return manifest


def rename_new(source, target):
    libc = ctypes.CDLL(None, use_errno=True)
    rename = libc.renameat2
    rename.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p, ctypes.c_uint]
    rename.restype = ctypes.c_int
    if rename(-100, os.fsencode(source), -100, os.fsencode(target), 1):
        err = ctypes.get_errno()
        raise OSError(err, os.strerror(err), str(target))


def restore(archive, target):
    target = Path(os.path.abspath(target))
    if os.path.lexists(target):
        raise FileExistsError('target already exists; live directories are never merged')
    if not target.parent.is_dir():
        raise ValueError('target parent must exist')
    with tempfile.TemporaryDirectory(prefix='.checkpoint-staging-', dir=target.parent) as td:
        staging = Path(td)
        with tarfile.open(archive, 'r:*') as stream:
            members = stream.getmembers()
            names = set()
            for m in members:
                relative_name(m.name)
                if m.name in names or not (m.isfile() or m.isdir()):
                    raise ValueError('duplicate member or unsupported link/device')
                names.add(m.name)
            if sum(m.size for m in members) > 4 * 1024**3:
                raise ValueError('checkpoint exceeds 4 GiB extraction limit')
            stream.extractall(staging, members=members, filter='data')
        roots = list(staging.iterdir())
        if len(roots) != 1 or not roots[0].is_dir():
            raise ValueError('checkpoint must have a single root directory')
        package = roots[0]
        manifest = verify_package(package)
        checkout = staging / 'verified_checkout'
        command = ['git', 'clone', '--no-hardlinks', '-b', manifest['branch'], str(package / '01_SOURCE/source.bundle'), str(checkout)]
        subprocess.run(command, check=True, capture_output=True)
        head = subprocess.check_output(['git', '-C', str(checkout), 'rev-parse', 'HEAD'], text=True).strip()
        if head != manifest['source_sha']:
            raise ValueError('bundle HEAD differs from delivery source version')
        subprocess.run(['git', '-C', str(checkout), 'fsck', '--connectivity-only'], check=True, capture_output=True)
        # Checksum-verified evidence remains separate; no replacement of tracked source.
        receipt = {'source_sha': head, 'scope': 'source history and packaged evidence; external assets/environment not restored', 'status': 'VERIFIED_CHECKPOINT'}
        shutil.rmtree(checkout)
        rename_new(package, target)
        return receipt

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path)
    parser.add_argument('target', type=Path)
    args = parser.parse_args()
    print(json.dumps(restore(args.archive, args.target), indent=2))
