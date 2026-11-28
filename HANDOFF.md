# V015.3 Handoff

Overall: `V015_3_PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION`.

The frozen V015.2 tree remains unchanged. V015.3 contains corrected occupancy
rebuild behavior, current pose-graph truth evaluation, corrected physical
occlusion evidence, LiDAR A/B evidence and a current real PhysX field run.

Start mapping:

```bash
cd /home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3
./START_V015_3_HEADLESS_MAPPING.sh
```

Start fusion:

```bash
./START_V015_3_HEADLESS_FUSION.sh
```

Stop safely:

```bash
./STOP_V015_3_ALL.sh
./CHECK_V015_3_STATUS.sh
```

Do not claim release eligibility while `BLOCKERS.md` contains FAIL/BLOCKED
items. GitHub has no authorized remote in this run.
