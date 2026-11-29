# PolarBear `pb2025_sentry_nav` Reference Research

## Identity

- URL: `https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav`
- Branch: `main`
- Commit: `8b23e297279a1eebba2f7a72659f2cd9e25c8c22`
- Latest release tag observed: `v1.3.2`.
- License: Apache-2.0.
- Environment: Ubuntu 22.04, ROS 2 Humble.

All seven submodule commits are pinned in
`manifests/V016_SOURCE_PROVENANCE.json`.

## Reviewed scope

- Package list and `package.xml` dependencies.
- Reality/simulation launch separation and YAML parameter sets.
- Namespaced ROS graph.
- TF/point-cloud transformation ownership.
- Docker and GitHub Actions workflow.
- Testing/lint configuration and external prior-map recovery.

## Architecture findings

- The repository separates simulation-only point-cloud conversion from the
  real sensor/LIO path.
- `loam_interface` explicitly handles the hidden LiDAR-origin-to-chassis
  transformation; this is a useful V016 pattern for the unresolved Team TaiHe
  coordinate contract.
- Reality and simulation parameters are separate files with shared launch
  arguments.
- The CI definition intentionally tests lint/build rather than claiming
  physical navigation success.
- Large prior maps are externalized instead of being placed in normal Git.

## Non-decisions

- Team TaiHe will not downgrade ROS 2 Jazzy to Humble.
- Nav2 packages will not be imported until the coordinate contract, map
  semantics and safety gate are approved.
- Third-party source code is retained only in the external research clone and
  not copied into the Team TaiHe repository.
