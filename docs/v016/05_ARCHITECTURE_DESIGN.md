# Team TaiHe V016 Architecture Design

## Design rule

V016 is an infrastructure and contract refactor. Existing V015 algorithms
remain evidence-producing baselines until each replacement has independent
tests and mentor admission.

## Layers

| Layer | Responsibility | Current implementation | V016 action |
| --- | --- | --- | --- |
| Simulation and assets | Isaac stage, robot USD, field and board assets | `scenes/`, `assets/external`, asset manifest | Harden provenance and read-only checks |
| Hardware/ROS interface | joints, IMU, LiDAR, camera, clock, TF | Isaac ROS bridge, `v014_motion_runtime.py` | Define message/frame/QoS contracts |
| Sensor and calibration | timestamps, intrinsics, extrinsics, calibration status | `config/*`, Fusion TF logic | Separate simulation truth and hardware calibration |
| Estimation/perception | SLAM, scoring, fusion | `sentry_slam`, `sentry_fusion` | Keep baseline; isolate reusable logic |
| Runtime and safety | lifecycle, ownership, watchdog, stop evidence | manager, safety state machine | Fail closed on nonfinite/stale inputs |
| Experiment management | run IDs, parameter snapshots, artifacts | provenance tooling, manifests | Make all stages immutable |
| Quality and delivery | tests, CI, recovery, review gates | pytest/ROS message tests, workflows | Add release-human gate and dependency checks |

## Ownership rules

- `map -> odom -> base_link` has one estimator owner.
- Ground Truth is evaluation-only and never appears in estimator inputs.
- Asset and formal-map files are read-only unless an explicit reviewed
  promotion operation is used.
- A safety stop is a measured state; process termination alone is not a stop
  confirmation.
- Every formal experiment has a unique run directory and a complete provenance
  manifest.

## Proposed package boundary

```text
sentry_assets       asset manifest, paths, provenance
sentry_interfaces   ROS messages/actions/services and frame contracts
sentry_drivers      Isaac/hardware adapters
sentry_calibration  intrinsics/extrinsics and time offsets
sentry_estimation   SLAM baseline and quality evaluation
sentry_fusion       projection and sparse-depth products
sentry_safety       watchdog, stop evidence, lifecycle guards
sentry_experiments  run IDs, manifests, evaluation entry
```

Only `sentry_slam` and `sentry_fusion` currently exist as runtime packages. The
other packages are design boundaries and are not created until migration tests
and mentor approval.

## Non-goals

- No autonomous navigation stack replacement in this round.
- No RL/deep-learning feature development.
- No long-distance motion or real-robot deployment.
- No claim that the current coordinate implementation is accepted.
