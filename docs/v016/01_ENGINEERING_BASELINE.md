# V016 Engineering Baseline

## Restored repository state

- Remote repository: `https://github.com/xkddyl/Team-TaiHe-Sentry`
- Starting branch: `fix/v015.4-r2-validation`
- Starting commit: `642942376903ef2b5693aefc1ab1c3673605400e`
- Working branch: `fix/v015.4-r3-remediation`
- `main`: `57ac5ffc2d9a58df21af953f9519e49ecb1b79e8`
- `dev/v015.4`: `28111f41dc6aa8cfade3832e3653c2dcae45a761`
- R1 checkpoint: `7c8c33a3ded7c2cfa7633ec362b3c10e86cdd071`
- Disaster recovery baseline: annotated tag `v015.3-handoff.3`
  (`a77980536c458047c6f3dfb4ff50537d051e5ed9`), peeled commit
  `3d26ace17a8330408d9cae699900222098b5e505`.

The initial worktree was clean. No local R3 branch or uncommitted R3 result was
found. Existing R1/R2 history was preserved and not overwritten.

## Source inventory

- Active ROS packages: 2 (`sentry_slam`, `sentry_fusion`).
- Python files excluding build/install/runtime blobs: 192.
- Shell files: 100.
- Markdown documents: 144.
- Main ROS integration nodes:
  - `slam_node.py`: 2471 lines.
  - `fusion_node.py`: 1531 lines.
- Large acceptance/report generators remain under `tools/`, including
  V015/V015.2/V015.3/V015.4 finalizers. They are historical tooling, not V016
  runtime ownership.

The large-node responsibility analysis confirms that V016 must keep the
existing validated algorithms as a baseline while extracting infrastructure,
not rewrite the SLAM/Fusion nodes under time pressure.

## Assets

`manifests/V016_ASSET_MANIFEST.json` pins 10 required assets by relative path,
size and SHA-256:

- robot USD and payload;
- V013/V014/V015 upstream scene layers;
- official RMUL2027 arena model and authored overlay;
- OpenCalib board assets.

The official field tag `rm2027-assets-20261015` is pinned to
`03097d5301078d0c69e93ebc3e4e282be9e053b6`. Reviewed robot assets are pinned
to `ea9258e321f6162dd3c1d7a5d9f48877c4742ec5`.

`scripts/check_asset_root.py` now returns non-zero on missing, size mismatch,
hash mismatch or invalid manifest. Recovery scripts use `set -e` and therefore
cannot continue with invalid assets.

## Environment and dependency baseline

- Ubuntu 24.04.5, Python 3.12.3.
- ROS 2 Jazzy, default ROS domain 57, `rmw_fastrtps_cpp`.
- Isaac Sim 6.0.1 toolchain at `Path.home()/RoboMaster/toolchains/isaac601_lab_beta2p1`.
- NVIDIA driver 595.99.02, RTX 4060 Laptop 8188 MiB.
- System Python package versions are pinned in `requirements.lock` and
  `manifests/V016_DEPENDENCY_LOCK.json`.
- `ffmpeg` is not present in `PATH`; video/transcode-dependent tests are
  `BLOCKED` until installed.

## Portability

`scripts/audit_portable_paths.py` reports PASS for active runtime/config/scene/
ROS source scripts. Historical reports may contain original-host paths as
provenance. Legacy RViz/URDF references to older V015.2 paths are not runtime
code ownership and are listed in the migration matrix.
