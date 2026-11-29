# Changelog

## V015.4-R1 Core Audit Remediation - 2026-11-29

- Added AUDIT-C01-C13 source audit and layered remediation matrix.
- Corrected occupancy sensor-origin semantics and exposed missing historical
  origins as blocked rather than guessed.
- Aligned source/YAML/installed/runtime parameters and captured a live ROS dump.
- Added bounded stamped prediction, ICP observability checks, explicit
  preprocessing semantics and same-input occupancy tests.
- Preserved TF input stamps, rejected stale mixed-time messages and added
  Ground Truth time-quality reporting.
- Added bounded Fusion queues, `Image.step` support and queue statistics.
- Moved route safety checks into per-sample state-machine decisions.
- Added measured stop confirmation, formal-map write protection, safe keyframe
  scan migration and unique experiment run manifests.
- Added 40 pure-logic tests and GitHub Actions CI.
- Overall status remains partial acceptance; simulation and human review are
  not claimed as complete.

## V015.3 Development Handoff - 2026-11-28

- Occupancy keyframe-history rebuild and per-keyframe audit.
- Corrected physical-occlusion pixel orientation and visibility classifier.
- Pose-graph before/after ATE, RPE, and map geometry against synchronized
  independent Ground Truth.
- Same-pose LiDAR scan-property A/B without changing installation.
- Current 38.34 m real PhysX route and 600 s segmented-motion soak.
- Formal-map overwrite protection.
- Source STEP inventory and protected archive membership check.
- Different-path archive extraction, ROS rebuild, and headless smoke PASS.
- Development handoff repository, persistent engineering memory, and disaster
  recovery entry points.
