"""Offline USD closure tests; run with the existing Isaac Python, never Kit."""
from pathlib import Path
import shutil

import pytest
try:
    from pxr import Sdf, Usd, UsdUtils
except ImportError:
    HAS_USD = False
else:
    HAS_USD = True
    from scripts.derive_portable_usd import derive, sha256

pytestmark = pytest.mark.skipif(
    not HAS_USD, reason='requires offline OpenUSD from the existing Isaac Python')


def make_layer(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    layer = Sdf.Layer.CreateAnonymous('fixture.usda')
    assert layer.ImportFromString('#usda 1.0\n' + text)
    assert layer.Export(str(path))
    return Sdf.Layer.FindOrOpen(str(path))


def test_binary_and_relative_dependencies_are_closed_and_relocatable(tmp_path):
    source = tmp_path / 'source'
    root = make_layer(source / 'root.usda', '''
(
    subLayers = [@left/part.usdc@, @right/part.usdc@]
)
''')
    for name in ['left', 'right']:
        (source / name).mkdir(exist_ok=True)
        (source / name / 'texture.png').write_bytes(name.encode())
        make_layer(source / name / 'part.usdc', f'''
def Xform "{name}" {{
    asset texture = @texture.png@
}}
''')
    hashes = {p: sha256(p) for p in source.rglob('*') if p.is_file()}
    output = tmp_path / 'derived'
    result = derive(source / 'root.usda', output, [source])
    assert result['layer_count'] == 3
    assert result['asset_count'] == 2
    assert result['prim_count'] == 2
    assert all(sha256(p) == h for p, h in hashes.items())
    moved = tmp_path / 'moved'
    shutil.move(output, moved)
    shutil.move(source, tmp_path / 'hidden-original')
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(
        Sdf.AssetPath(str(moved / result['derived_entry'])))
    assert not unresolved
    assert len(layers) == 3 and len(assets) == 2
    assert all(Path(p).is_relative_to(moved) for p in assets)
    assert {Path(p).read_bytes() for p in assets} == {b'left', b'right'}
    assert all(Path(layer.realPath).is_relative_to(moved) for layer in layers)


def test_unresolved_dependency_is_rejected_without_output(tmp_path):
    entry = tmp_path / 'root.usda'
    make_layer(entry, 'def Xform "World" {\n    asset texture = @missing.png@\n}')
    with pytest.raises(ValueError, match='unresolved'):
        derive(entry, tmp_path / 'out', [tmp_path])
    assert not (tmp_path / 'out').exists()


def test_unauthorized_dependency_and_existing_output_are_rejected(tmp_path):
    source = tmp_path / 'source'
    outside = tmp_path / 'outside.usda'
    make_layer(outside, 'def Xform "World" {}')
    root = make_layer(source / 'root.usda', '(subLayers = [@../outside.usda@])')
    with pytest.raises(ValueError, match='authorized'):
        derive(source / 'root.usda', tmp_path / 'out', [source])
    existing = tmp_path / 'existing'
    existing.mkdir()
    (existing / 'preserve').write_text('old')
    with pytest.raises(FileExistsError):
        derive(source / 'root.usda', existing, [tmp_path])
    assert (existing / 'preserve').read_text() == 'old'


def test_unselected_variant_dependency_is_not_silently_dropped(tmp_path):
    entry = tmp_path / 'root.usda'
    make_layer(entry, '''
def Xform "World" (
    variants = { string content = "empty" }
    prepend variantSets = "content"
) {
    variantSet "content" = {
        "empty" { }
        "hidden" {
            asset texture = @unselected_missing.png@
        }
    }
}
''')
    with pytest.raises(ValueError, match='unresolved'):
        derive(entry, tmp_path / 'out', [tmp_path])
    assert not (tmp_path / 'out').exists()


def test_report_inside_new_bundle_cannot_overwrite_derivation(tmp_path):
    import subprocess
    import sys
    source = tmp_path / 'source.usda'
    make_layer(source, 'def Xform "World" {}')
    output = tmp_path / 'bundle'
    report = output / 'DERIVATION.json'
    script = Path(__file__).resolve().parents[1] / 'scripts/derive_portable_usd.py'
    process = subprocess.run([sys.executable, str(script), '--entry', str(source),
                              '--output', str(output), '--allowed-root', str(tmp_path),
                              '--report', str(report)], capture_output=True, text=True)
    assert process.returncode != 0
    assert not output.exists()


def test_report_created_during_derivation_is_not_overwritten(tmp_path, monkeypatch):
    import sys
    import scripts.derive_portable_usd as module
    source = tmp_path / 'source.usda'
    make_layer(source, 'def Xform "World" {}')
    report = tmp_path / 'report.json'
    monkeypatch.setattr(sys, 'argv', ['derive', '--entry', str(source), '--output',
                        str(tmp_path / 'bundle'), '--allowed-root', str(tmp_path),
                        '--report', str(report)])

    def concurrent_report(*args):
        report.write_text('existing independent evidence')
        return {'status': 'STATIC_VERIFIED'}

    monkeypatch.setattr(module, 'derive', concurrent_report)
    with pytest.raises(FileExistsError):
        module.main()
    assert report.read_text() == 'existing independent evidence'


def test_dirty_cached_source_is_rejected_without_reloading_user_edits(tmp_path):
    source = tmp_path / 'source.usda'
    layer = make_layer(source, 'def Xform "World" {}')
    original_hash = sha256(source)
    Sdf.CreatePrimInLayer(layer, '/UnsavedEdit')
    assert layer.dirty
    with pytest.raises(ValueError, match='dirty'):
        derive(source, tmp_path / 'bundle', [tmp_path])
    assert layer.dirty and layer.GetPrimAtPath('/UnsavedEdit')
    assert sha256(source) == original_hash
    assert not (tmp_path / 'bundle').exists()
