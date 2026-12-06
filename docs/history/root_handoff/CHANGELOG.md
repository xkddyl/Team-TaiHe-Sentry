# Changelog

## V016-R4 Foundation Contract

- Hardened measured stop evidence against nonfinite, reversed, duplicate and
  sparse samples.
- Bound release approval to authorized reviewers, commit, expiry and evidence
  hashes, and wired the gate into GitHub release creation.
- Prevented map generations from carrying superseded files.
- Made asset restoration stage and verify before atomic promotion.
- Fixed scan-time SLAM state composition and IMU odometry-time matching.
- Fixed installed ROS launch resource lookup.
- Strengthened configuration and dependency contracts.
- Added separate same-process and cross-process DDS receipts.

This remains a development checkpoint, not mentor acceptance.

## V016 Development Baseline - 2026-11-29

- Restored R2 and created the isolated R3 remediation branch.
- Audited BIT, PolarBear and WMJ reference repositories with pinned commits and
  licenses; no third-party implementation was copied.
- Added V016 architecture, module migration, interface and risk documents.
- Added explicit NaN/time-gap safety faults.
- Made asset validation fail closed and pinned auxiliary assets.
- Unified dependency declarations and added layered environment checks.
- Added mandatory human-review release gate.
- Expanded runtime parameter snapshots to source defaults and unexpected keys.
- Result remains `PARTIAL_COMPLETION`; coordinate review and historical ICP
  ambiguity remain open.

## V015.4-R2 Independent Validation - 2026-11-29

- Independently reviewed AUDIT-C01-C13 instead of inheriting R1 PASS text.
- Added actual ROS Odometry, IMU, TF, PointCloud2 and Image message tests.
- Expanded parameter audit to all 55 static source defaults and 56 runtime
  dumped parameters.
- Added planar-normal ICP rejection and tightened known-transform tolerance.
- Fixed mono/RGBA/BGRA image consumption in the complete Fusion path.
- Added wall-clock trajectory watchdog and strict GT/PhysX/control-status stop
  evidence.
- Replaced two-step map replacement with `renameat2(RENAME_EXCHANGE)` and
  validated corruption, invalid manifest, save/load and abrupt-exit paths.
- Recorded a blocked physical `base_link` to SLAM frame conversion. C01/C04
  remain open pending human review.
- Deterministic original-vs-R1 occupancy outputs were identical on the same
  input and parameters.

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
