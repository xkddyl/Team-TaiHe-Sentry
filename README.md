# Team TaiHe Sentinel V015.3

This is a private-development handoff and disaster-recovery repository for the
RoboMaster 2027 autonomous sentry simulation.

Classification: **Development Handoff / Pre-release / Partial Acceptance**.
It is not a stable release.

## New developer or AI agent

Read, in order:

1. `AGENTS.md`
2. `project_memory/PROJECT_CONTEXT.md`
3. `project_memory/CURRENT_STATE.json`
4. `project_memory/TASK_QUEUE.json`
5. `project_memory/CHECKPOINT.json`
6. `project_memory/NEXT_ACTION.md`

Then run:

```bash
./BOOTSTRAP.sh --download-assets
./CHECK_ENVIRONMENT.sh
./CHECK_PROJECT_STATE.sh
./RESUME_DEVELOPMENT.sh
```

## Runtime

Mapping:

```bash
./START_V015_3_HEADLESS_MAPPING.sh
```

Camera/LiDAR fusion:

```bash
./START_V015_3_HEADLESS_FUSION.sh
./OPEN_V015_3_CAMERA_MONITOR.sh
```

Status and safe stop:

```bash
./CHECK_V015_3_STATUS.sh
./STOP_V015_3_ALL.sh
```

## Current truth

- V015.3 overall: `V015_3_PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION`
- Full-field coverage: FAIL
- Full-field timestamp matching: FAIL
- Camera writer/new-frame throughput: FAIL
- Swerve timeout stop: FAIL
- Independent dynamic pixel accuracy: BLOCKED
- Real hardware calibration: BLOCKED
- V015.4 development: not started

See `BLOCKERS.md`, `TEST_MATRIX.json`,
`reports/V015_3_FULL_ENGINEERING_REPORT.pdf`, and
`project_memory/KNOWN_ISSUES.md`.
