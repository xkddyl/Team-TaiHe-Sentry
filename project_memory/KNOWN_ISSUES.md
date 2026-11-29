# Known Issues

## Open Technical Work

1. V016 R3-01: physical base axis to SLAM frame remains blocked.
2. V016 R3-05: repeated structures can produce equal RMSE for different global
   poses; no independent historical global-pose truth.
3. V016: release readiness is intentionally blocked until human signatures.
4. V016: ffmpeg is absent from PATH.
5. V016: cross-device and clean-system dependency installation are NOT_TESTED.
6. R2-01: physical base-frame vertical axis and SLAM planar frame are not
   composed explicitly; C01/C04 remain blocked.
7. R2-02: no per-keyframe rosbag/TF/mechanical-state records exist for the
   historical 152-keyframe map.
8. R2-03: repeated-structure ICP and independent global pose correctness are
   still unproven.
9. R2-04: controlled Isaac safety and real stop confirmation remain untested.
10. R1-C01: all 152 historical formal keyframes lack a measurement-time sensor
   origin, so exact historical occupancy reconstruction is BLOCKED.
11. R1-C11: live in-simulation stop confirmation and communication/process
   fault injection remain NOT_TESTED pending human safety review.
12. V4-04: full-field timestamp matching is below 95%.
13. V4-06: frozen-region occupancy coverage is about 22.17%, below 90%.
14. V4-09: current camera wall-clock new-frame rate is about 0.80 Hz and the
   historical restart mean is about 1.09 Hz, below 5 Hz.
15. V4-10: dynamic pixel RMS is blocked without independent moving truth.
16. V4-07: a physically safe multi-region route is not established.
17. Cross-device recovery remains not tested.
18. Real hardware calibration data is unavailable.
19. Native SLDASM/SLDPRT files are not present.
20. The historical 3.07x observation-density experiment has no effective
    configuration snapshot or source commit; its original receipt remains.
21. SLAM/Fusion modularization is partial; `slam_node.py` still has a large
    integration responsibility.

## Resolved

- Keyframe-history occupancy rebuild on load/save.
- Non-mapping shutdown overwriting the formal map.
- Occlusion verifier pixel-orientation association.
- Relative camera-LiDAR depth mismatch due incorrect reference orientation.
- YAML/Python critical parameter drift, verified through a live ROS dump.
- TF wholesale timestamp rewriting and forced monotonic nanosecond stamps.
- Fusion image parsing ignoring `Image.step`.
- Raw-point range filtering using the translated point norm instead of the
  sensor-center range.
- Formal-map save being able to target the formal tree by default.
- Map manifests omitting complete file-set and unlisted-file checks.
- Experiment result paths that always overwrite `RESULT.json`.
- Stage-end-only route safety checks; per-sample safety state machine added.
- Fusion mono8 consumer crash and RGBA/BGRA channel normalization.
- ICP planar-normal degeneracy acceptance.
- Safety state machines that required another normal trajectory message.
- Two-step map directory replacement that could leave the target missing.
- Manifest invalid-schema and path traversal acceptance.
- Asset-check returned success despite FAIL status.
- Auxiliary asset repositories were not pinned.
- Runtime snapshot omitted source-default and unexpected-runtime coverage.
- Missing mandatory human-review release gate.

## Historical Evidence

Preserve `runs/occlusion/failures/`,
`runs/occupancy_root_cause/failures/`, and all V015.2 failure receipts.
