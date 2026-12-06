"""Actual SIGKILL of an owned restore child after a partial archive write."""
import hashlib
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from test_checkpoint_restore import package
from tools.restore_checkpoint import restore


def test_killed_restore_preserves_source_and_can_retry(tmp_path):
    archive, sha = package(tmp_path)
    original = hashlib.sha256(archive.read_bytes()).hexdigest()
    marker = tmp_path / "partial"
    target = tmp_path / "restored"
    code = """
import os,signal,sys,tarfile
from pathlib import Path
from tools.restore_checkpoint import restore
original=tarfile.copyfileobj
def partial(src,dst,length=None,exception=OSError,bufsize=None):
    if length and length>1:
        dst.write(src.read(1));dst.flush()
        Path(sys.argv[3]).write_text('one byte extracted')
        os.kill(os.getpid(),signal.SIGSTOP)
    return original(src,dst,length,exception,bufsize)
tarfile.copyfileobj=partial
restore(Path(sys.argv[1]),Path(sys.argv[2]))
"""
    child = subprocess.Popen([sys.executable, "-c", code, str(archive), str(target), str(marker)])
    try:
        deadline = time.monotonic() + 10
        while not marker.exists() and time.monotonic() < deadline and child.poll() is None:
            time.sleep(.02)
        assert marker.exists(), "child did not reach extraction"
        child.kill()
        assert child.wait(timeout=5) == -signal.SIGKILL
    finally:
        if child.poll() is None:
            child.kill()
            child.wait()
    assert not target.exists()
    residue = list(tmp_path.glob(".checkpoint-staging-*"))
    assert residue, "SIGKILL is expected to leave isolated temporary data"
    assert hashlib.sha256(archive.read_bytes()).hexdigest() == original
    assert restore(archive, target)["source_sha"] == sha
    # Existing orphan must never be promoted or merged by the retry.
    assert all(path.exists() for path in residue)
