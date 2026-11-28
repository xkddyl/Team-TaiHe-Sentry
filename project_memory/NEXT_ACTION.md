# Next Action

The highest-priority open task is `V4-06` occupancy correctness and coverage.

1. Preserve the V015.3 formal 152-keyframe/215-edge map.
2. Re-plan a three-lane route with at least 0.5 m safety margin.
3. Run HEADLESS_MAPPING against a new candidate map directory.
4. Evaluate time matching, ATE, RPE, and frozen-region coverage.
5. After route safety passes, optimize camera writer throughput.
6. Independent dynamic projection remains BLOCKED until independent moving truth exists.

Do not merge `dev/v015.4` to `main` while status is
`V015_4_PARTIAL_ACCEPTANCE_FAIL`.
