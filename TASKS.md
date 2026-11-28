| ID | Task | Priority | Status | Completion gate |
|---|---|---|---|---|
| P0-01 | 底盘超时停车机制修复 | P0 | FAIL | Timeout produces zero wheel targets and verified stop. |
| P0-02 | SLAM处理积压与实时性优化 | P0 | FAIL | At least 95% synchronized route samples; bounded queues. |
| P0-03 | 概率占据地图覆盖率及正确性 | P0 | FAIL | Frozen region coverage >= 0.90 with FREE/OCCUPIED/UNKNOWN. |
| P0-04 | 轨迹评价及位姿图优化验证 | P0 | PASS_WITH_LIMITS | Historical optimization improves graph without degrading evaluated ATE. |
| P1-05 | 相机writer与真实图像吞吐优化 | P1 | FAIL | Three cold starts and restarts sustain >=5 Hz real new frames. |
| P1-06 | 独立遮挡样本复测 | P1 | PASS | Precision >=0.95, recall >=0.80, leakage <=0.05. |
| P1-07 | 动态雷视投影独立评价 | P1 | BLOCKED | Independent RMS/P95/max for static and dynamic cases. |
| P0-08 | 正式地图保护及综合回归 | P0 | PASS | Fusion stop never overwrites larger formal keyframe history. |
| P2-09 | 真正多区域建图 | P2 | NOT_TESTED | Cover multiple independently observable field regions. |
| P2-10 | RViz完整机械模型动态验收 | P2 | PASS_WITH_LIMITS | All links/joints match live PhysX across full motion. |
| P2-11 | Headless启动根因调查 | P2 | PASS_WITH_LIMITS | Repeated headless cold start and mode switch without duplicate processes. |
| P2-12 | 跨设备运行验证 | P2 | NOT_TESTED | Second physical computer restores and runs. |
| P2-13 | 真实硬件参数收集 | P2 | BLOCKED | Exact camera/lens model and measured calibration provided. |
| P2-14 | 原始SolidWorks图纸缺项 | P2 | BLOCKED | Authorized SLDASM/SLDPRT source exists and is protected. |

No task is assigned to a person. Execute in ID priority order.
