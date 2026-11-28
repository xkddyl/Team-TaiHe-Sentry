# Known Issues

## Open Technical Work

1. P0-01: swerve `timeout_stop` still fails.
2. P0-02: full-field timestamp matching is below 95%.
3. P0-03: frozen-region occupancy coverage is about 22.17%, below 90%.
4. P1-05: current camera wall-clock new-frame rate is about 0.80 Hz and the
   historical restart mean is about 1.09 Hz, below 5 Hz.
5. P1-07: dynamic pixel RMS is blocked without independent moving truth.
6. P2-09: a physically safe multi-region route is not established.
7. P2-12: cross-device recovery remains not tested.
8. P2-13: real hardware calibration data is unavailable.
9. P2-14: native SLDASM/SLDPRT files are not present.

## Resolved

- Keyframe-history occupancy rebuild on load/save.
- Non-mapping shutdown overwriting the formal map.
- Occlusion verifier pixel-orientation association.
- Relative camera-LiDAR depth mismatch due incorrect reference orientation.

## Historical Evidence

Preserve `runs/occlusion/failures/`,
`runs/occupancy_root_cause/failures/`, and all V015.2 failure receipts.
