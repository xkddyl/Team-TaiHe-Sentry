# BIT `navi_minco_bit` Reference Research

## Identity

- URL: `https://github.com/Walker152/navi_minco_bit`
- Branch: `master`
- Commit: `8288b7520ecb635bb27f16b0d49e3cf304f37a72`
- License: Apache-2.0.
- Environment: Ubuntu 22.04, ROS 2 Humble, C++17, Ignition Gazebo.
- Submodule: `src/simulation` at `be40e3dbf0c493db17e5d6f019697c2399546fa0`.

## Reviewed scope

- Root architecture and data flow.
- Package responsibilities for Point-LIO, ROGMap, MINCO planner/controller,
  behavior tree, communication and simulation adapters.
- `package.xml` dependency boundaries for selected packages.
- Launch, YAML, behavior-tree and simulation file organization.

## Architecture findings

- Sensor driver, LIO, mapping, planning, control, decision and communication
  are separate packages with explicit topic contracts.
- The mapping layer exposes a process-internal query interface to planning;
  map consumers do not repeatedly serialize the full map over ROS.
- Prior-map/online-map fusion is conservative: prior occupied cells are added,
  but prior free space does not erase online observations.
- Runtime performance instrumentation is documented per stage.
- The simulation package is a replaceable adapter rather than a dependency of
  the algorithm cores.

## Applicability to Team TaiHe

Adopt the boundaries and observability patterns, not the algorithms:

- Keep sensor adapters, map queries, safety and planning interfaces separate.
- Define map query ownership before introducing any future planner.
- Expose queue depth, processing latency, rejected data and provenance.
- Keep Isaac-specific code outside algorithm packages.

No BIT source code was copied. Its ROS distribution and robot-specific
calibration are not compatible with the current Jazzy/RMUL2027 baseline without
separate validation.
