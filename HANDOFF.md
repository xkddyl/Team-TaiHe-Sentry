# V015.3 Handoff

Classification: `DEVELOPMENT_HANDOFF_PRE_RELEASE_PARTIAL_ACCEPTANCE`.

Overall technical state: `V015_3_PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION`.

The frozen V015.2 tree remains unchanged. V015.3 contains corrected occupancy
rebuild behavior, current pose-graph truth evaluation, corrected physical
occlusion evidence, LiDAR A/B evidence and a current real PhysX field run.

## Restore on a new computer

```bash
git clone https://github.com/xkddyl/Team-TaiHe-Sentry.git
cd Team-TaiHe-Sentry
./BOOTSTRAP.sh --download-assets
./CHECK_ENVIRONMENT.sh
./CHECK_PROJECT_STATE.sh
```

## Start mapping

```bash
./START_V015_3_HEADLESS_MAPPING.sh
```

## Start fusion

```bash
./START_V015_3_HEADLESS_FUSION.sh
```

## Stop safely

```bash
./STOP_V015_3_ALL.sh
./CHECK_V015_3_STATUS.sh
```

The default next task is `P0-01` in `project_memory/TASK_QUEUE.json`.
