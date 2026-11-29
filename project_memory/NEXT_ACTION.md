# Next Action

The highest-priority task is `R1-HUMAN-REVIEW`.

1. Review `docs/audit/HUMAN_REVIEW_REQUIRED.md`.
2. Confirm the LiDAR/base coordinate derivation and the decision not to guess
   missing origins for the historical 152 keyframes.
3. Confirm SLAM time interpolation, TF stamp semantics, ICP quality thresholds
   and the occupancy model.
4. Approve a bounded low-speed simulation plan for stop confirmation, time
   rollback, communication loss and queue fault injection.
5. Only after that review, run a separately receipted controlled simulation.
6. Do not execute a new long-distance motion route before safety approval.
7. Do not merge `fix/v015.4-core-audit` to `main`; V015.4-R1 is not a stable
   release.

Current evidence:

- `docs/audit/V015_4_CODE_AUDIT.md`
- `docs/audit/REMEDIATION_MATRIX.json`
- `reports/V015_4_R1_REMEDIATION_REPORT.md`
- `runs/v015_4_r1_static_validation/UNIT_TEST_RESULT.json`
