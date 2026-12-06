当前阶段已冻结，等待人工技术评审。验收矩阵见 manifests/PB_FINAL_ACCEPTANCE_MATRIX.json，答辩及正式清单见 docs/PB_STUDENT_REVIEW.md，恢复入口见 docs/PB_REVIEW_OPERATION_INDEX.md。

# Team-TaiHe-Sentry 当前PB研究检查点

当前分支 fix/v016-night-reliability-20261206。PB整体待验收，Nav2独立组件已取得Action接口回执。

当前操作入口见 [PB检查点指南](docs/PB_CHECKPOINT_GUIDE.md)，阶段结论见 [本轮报告](reports/PB_CHECKPOINT_20261206.md)。下文保留历史R4基线说明。

# S-ROS-FUSION-01 V016 Development Baseline

Current remediation/architecture branch: `fix/v016-r4-foundation-contract`,
based on frozen R3 commit `30a79e4` and ultimately `dev/v015.4@28111f4`.

Current result: `V016_R4_PARTIAL_COMPLETION`, not mentor-accepted.

R4 completed production fixes for scan-time state composition, measured-stop
evidence, evidence-bound human approval, map generations, staged assets,
installed ROS resources, configuration safety and communication-test labels.
Physical `base_link` to SLAM frame conversion, physical stopping, real
hardware and human approval remain blocked or not tested.

Start here:

- `docs/audit/R2_INDEPENDENT_REVIEW.md`
- `docs/audit/R2_VALIDATION_MATRIX.json`
- `docs/audit/STUDENT_DEFENSE_QUESTIONS.md`
- `docs/audit/HUMAN_REVIEW_REQUIRED.md`
- `docs/v016/01_ENGINEERING_BASELINE.md`
- `docs/v016/05_ARCHITECTURE_DESIGN.md`
- `reports/V016_OVERNIGHT_DEVELOPMENT_REPORT.md`
- `reports/V016_R4_REMEDIATION_REPORT.md`
- `reports/V016_R4_MENTOR_REVIEW.md`
- `runs/v016_r4/20261130T003726_CST/R4_TRACEABILITY_MATRIX.json`
- `project_memory/NEXT_ACTION.md`

Do not merge this branch to `main`, create a stable release, or start
long-distance motion without human review. `RELEASE_READINESS_GATE.sh` is
expected to remain blocked until signatures exist.

## V015.3 base

Headless-first V015.3 derivative of the frozen V015.2 tree. This candidate
contains corrected keyframe-history occupancy rebuilds, ground-truth-isolated
pose-graph evaluation, corrected physical-occlusion association, LiDAR scan
A/B evidence, real PhysX field motion and portable migration tooling.

Current result: `V015_3_PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION`.

Remote handoff and disaster recovery:

```bash
git clone https://github.com/xkddyl/Team-TaiHe-Sentry.git
cd Team-TaiHe-Sentry
export ISAAC_SIM_ROOT=/path/to/compatible/isaac-sim
./BOOTSTRAP.sh --download-assets
./CHECK_ENVIRONMENT.sh
./CHECK_PROJECT_STATE.sh
```

Checkpoint `v015.3-handoff.3` freezes the validated disaster-recovery source.
Large immutable assets remain referenced from `v015.3-handoff.2` by size and
SHA-256. Both are private development handoffs, pre-releases and
partial-acceptance archives. They are not stable releases.

Mapping:

```bash
./START_V015_3_HEADLESS_MAPPING.sh
```

Fusion:

```bash
./START_V015_3_HEADLESS_FUSION.sh
```

Safe stop:

```bash
./STOP_V015_3_ALL.sh
./CHECK_V015_3_STATUS.sh
```

Review `STATUS.json`, `TEST_MATRIX.json`, `BLOCKERS.md`,
`reports/V015_3_FULL_ENGINEERING_REPORT.md`,
`reports/V015_3_GITHUB_DISASTER_RECOVERY_REPORT.md`, and the persistent state
under `project_memory/`.
