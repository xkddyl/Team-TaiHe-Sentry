import hashlib
import json
import subprocess
import tarfile
from pathlib import Path
import pytest
from tools.restore_checkpoint import restore, verify_package


def package(tmp_path, *, wrong_source=False, corrupt=False):
    repo=tmp_path/'repo';repo.mkdir()
    def git(*args):return subprocess.check_output(['git','-C',str(repo),*args],text=True).strip()
    git('init','-q','-b','fixture');git('config','user.email','fixture@example.invalid');git('config','user.name','Fixture')
    (repo/'file').write_text('original');git('add','.');git('commit','-qm','fixture');sha=git('rev-parse','HEAD')
    root=tmp_path/'package';(root/'01_SOURCE').mkdir(parents=True)
    git('bundle','create',str(root/'01_SOURCE/source.bundle'),'fixture')
    (root/'MANIFEST.json').write_text(json.dumps({'source_sha':'0'*40 if wrong_source else sha,'branch':'fixture'}))
    sums=[hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.relative_to(root).as_posix() for p in root.rglob('*') if p.is_file()]
    (root/'SHA256SUMS').write_text('\n'.join(sums)+'\n')
    if corrupt:(root/'MANIFEST.json').write_text('{}')
    archive=tmp_path/'package.tar.gz'
    with tarfile.open(archive,'w:gz') as stream:stream.add(root,arcname='package')
    return archive,sha


def test_restore_validates_history_and_never_overwrites(tmp_path):
    archive,sha=package(tmp_path);target=tmp_path/'restored'
    assert restore(archive,target)['source_sha']==sha
    assert verify_package(target)['source_sha']==sha
    before=(target/'MANIFEST.json').read_bytes()
    with pytest.raises(FileExistsError):restore(archive,target)
    assert (target/'MANIFEST.json').read_bytes()==before


@pytest.mark.parametrize('variant',['corrupt','wrong_source'])
def test_restore_rejects_invalid_generation_without_target(tmp_path,variant):
    archive,_=package(tmp_path,**{variant:True});target=tmp_path/'restored'
    with pytest.raises(ValueError):restore(archive,target)
    assert not target.exists()
    assert not list(tmp_path.glob('.checkpoint-staging-*'))
