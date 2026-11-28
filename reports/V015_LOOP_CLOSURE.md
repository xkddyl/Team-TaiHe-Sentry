# V015 Loop Closure

## Implementation

The SLAM node forms keyframes from real motion. A loop is tested only after
the age and search-radius gates. It stores a voxel-downsampled live scan with
each keyframe and performs real scan-to-keyframe ICP against the candidate.

Parameters:

- Search radius: 1.20 m.
- Minimum age: 8.0 s.
- Maximum ICP RMSE: 0.08 m.
- Minimum correspondences: 100.
- Maximum accepted correction: 0.20 m / 0.20 rad.
- Ground Truth in loop closure: forbidden.

## Latest run

- Status: `V015_LOOP_CLOSURE_PASS`.
- Events: `2`.
- Accepted: `1`.
- Closed-route displacement: `0.07055288873575843` m.

An accepted event applies a pose correction based on actual scan geometry.
Historical pose-graph reoptimization is not claimed and remains a future
enhancement.
