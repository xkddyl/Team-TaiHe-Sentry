#!/usr/bin/env python3
"""Derive a closed, local USD asset graph without changing source layers or starting Kit."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile

from pxr import Ar, Sdf, Usd, UsdUtils


def sha256(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def dependencies(entry):
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(entry)))
    if unresolved:
        raise ValueError(f'unresolved USD dependencies: {sorted(unresolved)}')
    if not layers:
        raise ValueError('USD entry did not resolve to a layer')
    return layers, assets


def derive(entry, destination, allowed_roots):
    entry = Path(entry).resolve(strict=True)
    destination = Path(destination).absolute()
    if destination.exists():
        raise FileExistsError(f'refusing existing destination: {destination}')
    allowed_roots = [Path(p).resolve(strict=True) for p in allowed_roots]
    layers, assets = dependencies(entry)
    dirty_layers = [layer.identifier for layer in layers if layer.dirty]
    if dirty_layers:
        raise ValueError(f'refusing dirty cached source layers: {dirty_layers}')
    sources = {Path(layer.realPath).resolve(): layer for layer in layers}
    for asset in assets:
        sources.setdefault(Path(asset).resolve(), None)
    if entry not in sources:
        raise ValueError('entry is not in the dependency closure')
    for path in sources:
        if not path.is_file() or not any(path.is_relative_to(root) for root in allowed_roots):
            raise ValueError(f'asset outside authorized local roots: {path}')
    hashes = {path: sha256(path) for path in sources}
    # Source identity, not basename, disambiguates equally named files and their
    # different relative dependency contexts. The manifest preserves provenance.
    mapping = {path: Path('assets') / hashlib.sha256(str(path).encode()).hexdigest() / path.name
               for path in sources}
    destination.parent.mkdir(parents=True, exist_ok=True)
    stage_dir = Path(tempfile.mkdtemp(prefix='.usd-derive-', dir=destination.parent))
    try:
        rewrites = []
        for path, source_layer in sorted(sources.items()):
            output = stage_dir / mapping[path]
            output.parent.mkdir(parents=True, exist_ok=True)
            if source_layer is None:
                shutil.copyfile(path, output)
                continue
            derived_layer = Sdf.Layer.CreateAnonymous(path.name)
            derived_layer.TransferContent(source_layer)

            def rewrite(authored):
                if not authored:
                    return authored
                anchored = Sdf.ComputeAssetPathRelativeToLayer(source_layer, authored)
                resolved = str(Ar.GetResolver().Resolve(anchored))
                if not resolved or Path(resolved).resolve() not in mapping:
                    raise ValueError(f'unresolved asset in {path}: {authored}')
                dependency = Path(resolved).resolve()
                replacement = os.path.relpath(mapping[dependency], mapping[path].parent)
                rewrites.append({'layer': str(path), 'authored': authored,
                                 'resolved_source': str(dependency), 'derived': replacement})
                return replacement

            UsdUtils.ModifyAssetPaths(derived_layer, rewrite)
            if not derived_layer.Export(str(output)):
                raise RuntimeError(f'USD export failed: {output}')
        derived_entry = stage_dir / mapping[entry]
        derived_layers, derived_assets = dependencies(derived_entry)
        for path in [layer.realPath for layer in derived_layers] + list(derived_assets):
            if not Path(path).resolve().is_relative_to(stage_dir):
                raise ValueError(f'derived dependency escapes output: {path}')
        original_stage = Usd.Stage.Open(str(entry))
        derived_stage = Usd.Stage.Open(str(derived_entry))
        if not original_stage or not derived_stage:
            raise ValueError('USD stage could not be composed')
        errors = list(original_stage.GetCompositionErrors()) + list(derived_stage.GetCompositionErrors())
        if errors:
            raise ValueError(f'USD composition errors: {[str(error) for error in errors]}')
        def topology(stage):
            return [(str(prim.GetPath()), prim.GetTypeName(), prim.IsActive(), prim.IsInstanceable())
                    for prim in stage.TraverseAll()]
        original_topology = topology(original_stage)
        if not original_topology or original_topology != topology(derived_stage):
            raise ValueError(f'derived stage prim topology differs: original={original_topology}, derived={topology(derived_stage)}')
        rows = []
        for source in sorted(sources):
            if sha256(source) != hashes[source]:
                raise ValueError(f'source changed during derivation: {source}')
            output = stage_dir / mapping[source]
            rows.append({'source': str(source), 'source_sha256': hashes[source],
                         'derived': str(mapping[source]), 'derived_sha256': sha256(output),
                         'source_size_bytes': source.stat().st_size,
                         'derived_size_bytes': output.stat().st_size,
                         'kind': 'usd_layer' if sources[source] is not None else 'asset'})
        result = {'schema': 'TAIHE-SENTRY-DERIVED-USD-001', 'status': 'STATIC_VERIFIED',
                  'generator_sha256': sha256(Path(__file__)),
                  'source_entry': str(entry), 'derived_entry': str(mapping[entry]),
                  'destination': str(destination), 'allowed_roots': list(map(str, allowed_roots)),
                  'usd_version': list(Usd.GetVersion()), 'layer_count': len(layers),
                  'asset_count': len(assets), 'unresolved': [], 'prim_count': len(original_topology),
                  'files': rows, 'rewrites': rewrites,
                  'limits': 'Concurrent generation to the same destination is unsupported. Offline dependency and composition check only; Kit schemas, rendering, sensors, articulation and ROS are NOT_TESTED.'}
        (stage_dir / 'DERIVATION.json').write_text(json.dumps(result, indent=2) + '\n')
        os.rename(stage_dir, destination)
        return result
    finally:
        if stage_dir.exists():
            shutil.rmtree(stage_dir)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--entry', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--allowed-root', action='append', type=Path, required=True)
    parser.add_argument('--report', type=Path, required=True)
    args = parser.parse_args()
    # The report must not overwrite a newly exported asset or DERIVATION.json.
    if args.report.resolve().is_relative_to(args.output.resolve()):
        raise ValueError('report must be outside the derived output directory')
    if args.report.exists():
        raise FileExistsError(f'refusing existing report: {args.report}')
    try:
        result = derive(args.entry, args.output, args.allowed_root)
        code = 0
    except Exception as error:
        result = {'status': 'FAIL', 'source_entry': str(args.entry), 'error': str(error)}
        code = 1
    args.report.parent.mkdir(parents=True, exist_ok=True)
    with args.report.open('x', encoding='utf-8') as stream:
        stream.write(json.dumps(result, indent=2) + '\n')
    print(json.dumps({k: v for k, v in result.items() if k not in ('files', 'rewrites')}))
    raise SystemExit(code)


if __name__ == '__main__':
    main()
