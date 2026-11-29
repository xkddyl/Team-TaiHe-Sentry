# S-ROS-FUSION-01 V016 Development Baseline

Current remediation/architecture branch: `fix/v015.4-r3-remediation`,
based on R2 commit `6429423` and frozen `dev/v015.4@28111f4`.

Current result: `PARTIAL_COMPLETION`, not mentor-accepted.

R3 completed the reference-project study, V016 architecture baseline,
asset/dependency locks, fail-closed recovery checks and human release gate.
Physical `base_link` to SLAM frame conversion remains blocked. No new
long-distance motion was run.

Start here:

- `docs/audit/R2_INDEPENDENT_REVIEW.md`
- `docs/audit/R2_VALIDATION_MATRIX.json`
- `docs/audit/STUDENT_DEFENSE_QUESTIONS.md`
- `docs/audit/HUMAN_REVIEW_REQUIRED.md`
- `docs/v016/01_ENGINEERING_BASELINE.md`
- `docs/v016/05_ARCHITECTURE_DESIGN.md`
- `reports/V016_OVERNIGHT_DEVELOPMENT_REPORT.md`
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
