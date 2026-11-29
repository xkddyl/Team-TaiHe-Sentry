# S-ROS-FUSION-01 V015.4-R1

Current remediation branch: `fix/v015.4-core-audit`, based on frozen
`dev/v015.4@28111f4`.

Current result: `V015_4_R1_CORE_REMEDIATION_PARTIAL_ACCEPTANCE`.

The R1 round completed static fixes and 40 pure-logic tests for the
AUDIT-C01-C13 source findings. Coordinate math, SLAM timing, TF/Ground Truth
semantics, ICP degeneracy, occupancy semantics, control safety and research
design remain `PENDING_HUMAN_REVIEW`. No new long-distance motion was run.

Start here:

- `docs/audit/V015_4_CODE_AUDIT.md`
- `docs/audit/REMEDIATION_MATRIX.json`
- `docs/audit/HUMAN_REVIEW_REQUIRED.md`
- `reports/V015_4_R1_REMEDIATION_REPORT.md`
- `project_memory/NEXT_ACTION.md`

Do not merge this branch to `main` or describe it as a stable release.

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
