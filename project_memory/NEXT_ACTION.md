# Next Action

The highest-priority open task is `R3-01` coordinate review.

1. Review `base_link -> SLAM planar frame` using
   `docs/audit/R2_INDEPENDENT_REVIEW.md`.
2. Approve or reject the fixed rotation before any map/motion acceptance.
3. Keep historical 152-keyframe reconstruction blocked.
4. Review R3-05 repeated-structure ICP evidence.
5. After safety approval, run a bounded controlled ROS/Isaac regression.
6. Do not merge `fix/v015.4-r3-remediation` to `main`.

Current evidence:

- `docs/v016/01_ENGINEERING_BASELINE.md`
- `docs/v016/05_ARCHITECTURE_DESIGN.md`
- `docs/v016/09_RISK_REGISTER.md`
- `runs/v016_overnight/R3_CLOSURE_MATRIX.json`
- `reports/V016_OVERNIGHT_DEVELOPMENT_REPORT.md`
