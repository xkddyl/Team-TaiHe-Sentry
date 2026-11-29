# Next Action

The highest-priority task is `R2-COORDINATE-REVIEW`.

1. Review the actual ROS axes and the `base_link -> SLAM planar frame`
   rotation in `docs/audit/R2_INDEPENDENT_REVIEW.md`.
2. Approve or reject the proposed `R_slam_from_base`; do not infer it only from
   current screenshots.
3. Keep historical occupancy reconstruction blocked because the 152 formal
   keyframes have no acquisition-time rosbag/TF/mechanical-state evidence.
4. Review the safety watchdog and strict stop-evidence design.
5. After human approval, run only a bounded controlled simulation for ROS
   message/TF/safety regression. Long-distance motion remains prohibited.
6. Do not merge `fix/v015.4-r2-validation` to `main`.

Current evidence:

- `docs/audit/R2_INDEPENDENT_REVIEW.md`
- `docs/audit/R2_VALIDATION_MATRIX.json`
- `reports/V015_4_R2_VALIDATION_REPORT.md`
- `runs/v015_4_r2_validation/TEST_RESULT.json`
