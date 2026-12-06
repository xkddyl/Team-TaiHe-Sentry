# V015.3 Handoff

Overall: `V015_3_PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION`.

The frozen V015.2 tree remains unchanged. V015.3 contains corrected occupancy
rebuild behavior, current pose-graph truth evaluation, corrected physical
occlusion evidence, LiDAR A/B evidence and a current real PhysX field run.

Repository and recovery entry:

```bash
git clone https://github.com/xkddyl/Team-TaiHe-Sentry.git
cd Team-TaiHe-Sentry
export ISAAC_SIM_ROOT=/path/to/compatible/isaac-sim
./BOOTSTRAP.sh --download-assets
```

The source checkpoint is `v015.3-handoff.3`. Large immutable assets are reused
from `v015.3-handoff.2` and verified by their recorded size and SHA-256. These
are private pre-release/development handoffs, not stable releases.

Start mapping:

```bash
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

Do not claim technical acceptance while `BLOCKERS.md` contains FAIL/BLOCKED
items. The remote handoff preserves those open items rather than relabeling
them.
