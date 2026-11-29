# Known Issues

## Open Technical Work

1. R1-C01: all 152 historical formal keyframes lack a measurement-time sensor
   origin, so exact historical occupancy reconstruction is BLOCKED.
2. R1-C11: live in-simulation stop confirmation and communication/process
   fault injection remain NOT_TESTED pending human safety review.
3. V4-04: full-field timestamp matching is below 95%.
4. V4-06: frozen-region occupancy coverage is about 22.17%, below 90%.
5. V4-09: current camera wall-clock new-frame rate is about 0.80 Hz and the
   historical restart mean is about 1.09 Hz, below 5 Hz.
6. V4-10: dynamic pixel RMS is blocked without independent moving truth.
7. V4-07: a physically safe multi-region route is not established.
8. Cross-device recovery remains not tested.
9. Real hardware calibration data is unavailable.
10. Native SLDASM/SLDPRT files are not present.
11. The historical 3.07x observation-density experiment has no effective
    configuration snapshot or source commit; its original receipt remains.
12. SLAM/Fusion modularization is partial; `slam_node.py` still has a large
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

## Historical Evidence

Preserve `runs/occlusion/failures/`,
`runs/occupancy_root_cause/failures/`, and all V015.2 failure receipts.
