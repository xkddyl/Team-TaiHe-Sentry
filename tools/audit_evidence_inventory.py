"""Bounded, resumable verification of explicitly supplied artifact manifests.

Private layer backups are deferred, not accepted. Archive indices are discovery
only; a member without a content hash is never reported as verified.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tarfile
from collections import Counter


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def save(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(path.suffix + '.tmp')
    temp.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')
    os.replace(temp, path)


def inventory(root, manifests, output, archives=()):
    root = root.resolve()
    cache_file = output / 'hash_cache.json'
    cache = json.loads(cache_file.read_text()) if cache_file.exists() else {}
    tracked = set(subprocess.check_output(['git', '-C', str(root), 'ls-files', '-z']).decode().split('\0'))
    archive_members = {}
    for archive in archives:
        stat = archive.stat()
        key = str(archive.resolve())
        index = output / ('archive_' + hashlib.sha256(key.encode()).hexdigest()[:16] + '.json')
        identity = [stat.st_size, stat.st_mtime_ns]
        record = json.loads(index.read_text()) if index.exists() else {}
        if record.get('identity') != identity:
            with tarfile.open(archive, 'r:*') as stream:
                members = {m.name: m.size for m in stream if m.isfile()}
            record = {'archive': key, 'identity': identity, 'members': members, 'content_verified': False}
            save(index, record)
        for name in record['members']:
            archive_members.setdefault(name.lstrip('./'), []).append(key)
    rows = []
    for manifest in manifests:
        data = json.loads(manifest.read_text())
        entries = data.get('files', data.get('artifacts', []))
        for entry in entries:
            name = str(Path(data.get('root', '')) / entry['path'])
            path = root / name
            row = {'manifest': str(manifest.relative_to(root)), 'path': name,
                   'expected_sha256': entry.get('sha256'),
                   'expected_size': entry.get('size_bytes', entry.get('bytes', entry.get('size'))),
                   'storage': 'GIT_TRACKED' if name in tracked else 'LOCAL_ONLY'}
            if not path.resolve().is_relative_to(root):
                row.update(status='DEFERRED_EXTERNAL_ASSET', storage='EXTERNAL')
            elif not path.is_file():
                matches = archive_members.get(name, [])
                row.update(status='ARCHIVE_MEMBER_NOT_HASHED' if matches else 'MISSING', archives=matches)
            elif path.name.startswith('original_layer') or path.stat().st_size > 128 * 1024 * 1024:
                row.update(status='DEFERRED_LARGE_OR_PRIVATE', actual_size=path.stat().st_size)
            else:
                stat = path.stat()
                identity = ':'.join(map(str, (stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns)))
                if identity not in cache:
                    value = digest(path)
                    after = path.stat()
                    if (after.st_size, after.st_mtime_ns, after.st_ctime_ns) != (stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns):
                        raise RuntimeError('file changed while hashing: ' + name)
                    cache[identity] = value
                    save(cache_file, cache)
                row.update(actual_size=stat.st_size, actual_sha256=cache[identity])
                row['status'] = 'VERIFIED' if row['expected_sha256'] == cache[identity] and row['expected_size'] == stat.st_size else 'MISMATCH_OR_INCOMPLETE_CONTRACT'
            rows.append(row)
        save(output / 'inventory.json', {'complete': False, 'rows': rows})
    result = {'complete': True, 'scope': 'explicit manifests only; deferred assets are NOT verified',
              'registrations': len(rows), 'unique_paths': len({r['path'] for r in rows}),
              'status_counts': dict(Counter(r['status'] for r in rows)), 'rows': rows}
    save(output / 'inventory.json', result)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--archive', type=Path, action='append', default=[])
    parser.add_argument('manifests', type=Path, nargs='+')
    args = parser.parse_args()
    result = inventory(args.root, [p.resolve() for p in args.manifests], args.output, args.archive)
    print(json.dumps({k: v for k, v in result.items() if k != 'rows'}, ensure_ascii=False))
