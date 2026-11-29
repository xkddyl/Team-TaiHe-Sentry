# V016 Engineering and Remote Recovery Rules

This project is on `fix/v016-r4-foundation-contract`, based on frozen R3
commit `30a79e4` and ultimately `dev/v015.4@28111f4`. Preserve every earlier
candidate tree, original robot CAD, RMUL2027 arena source, OpenCalib source,
formal map and historical receipt. Never write through shared hard links into
a frozen baseline.

## New agent entry sequence

1. Read `README.md`, `project_memory/PROJECT_CONTEXT.md`,
   `project_memory/CURRENT_STATE.json`, `project_memory/TASK_QUEUE.json`,
   `project_memory/CHECKPOINT.json`, `project_memory/NEXT_ACTION.md`,
   `docs/audit/V015_4_CODE_AUDIT.md`,
   `docs/audit/REMEDIATION_MATRIX.json`, and
   `docs/audit/HUMAN_REVIEW_REQUIRED.md`.
   For R2, also read `docs/audit/R2_INDEPENDENT_REVIEW.md`,
   `docs/audit/R2_VALIDATION_MATRIX.json`, and
   `reports/V015_4_R2_VALIDATION_REPORT.md`.
   For V016, read every `docs/v016/` file and
   `runs/v016_overnight/R3_CLOSURE_MATRIX.json`.
   For R4, also read all `docs/audit/R4_*`,
   `runs/v016_r4/20261130T003726_CST/R4_TRACEABILITY_MATRIX.json`, and
   `reports/V016_R4_REMEDIATION_REPORT.md`.
2. Run `git status --short --branch`.
3. Run `CHECK_ENVIRONMENT.sh` and `CHECK_PROJECT_STATE.sh`.
4. Confirm local assets, release assets, and the task dependency graph.
5. Continue the highest-priority unfinished task without rebuilding completed
   work.

## Runtime

- Default to `HEADLESS_MAPPING`.
- Use `HEADLESS_FUSION` for camera, LiDAR projection, sparse-depth, or colored
  point-cloud acceptance.
- Use `HEADLESS_ACCEPTANCE` for automated regression.
- Use `GUI_INSPECTION` only for visual inspection or dedicated recording.
- Never run two full Isaac Sim instances for this project.
- Before stopping or changing modes, command zero linear velocity, zero yaw
  rate, and verify zero wheel targets.
- Missing stop evidence is a failure, not a PASS.
- Stop only processes whose ownership is proven by PID, cwd, command line, or
  V015.3 PID files.

## Truthfulness

- Motion evidence must come from PhysX and simulation-time Ground Truth.
- Never set a robot world pose during a motion test to manufacture motion.
- Keep Ground Truth out of estimator input, mapping, loop closure, pose-graph
  constraints, and relocalization.
- RTX MID-360S is an engineering rotary surrogate. No Livox non-repetitive
  path or point-wise deskew may be claimed without independent proof.
- Dynamic pixel RMS requires independent point or image correspondence.
- Real camera/LiDAR/IMU calibration remains `BLOCKED` until hardware data is
  supplied.
- Do not execute a new long-distance route before human safety review.

## Preservation and reporting

- Preserve all FAIL, BLOCKED, NOT_TESTED, and PASS_WITH_LIMITS receipts.
- Never lower a frozen threshold or rewrite a receipt to obtain PASS.
- Every acceptance claim cites a machine-readable receipt from an actual run.
- Every formal module has a complete Chinese engineering report.
- Distinguish `STATIC_FIX_VERIFIED`, `UNIT_TEST_PASS`,
  `SIMULATION_TEST_PASS`, `FAIL`, `BLOCKED`, `NOT_TESTED` and
  `PENDING_HUMAN_REVIEW`; never collapse them into one PASS.
- Distinguish wall time, simulation time, source sensor rate, algorithm rate,
  and video container FPS.
- Update project memory, task queue, and checkpoint at the end of every stage.
- Follow `ENGINEERING_REPORT_POLICY.md`.
- Run `CHECK_HUMAN_REVIEW_GATE.sh` before any release operation. Only
  `--development` may be used for an intermediate checkpoint, and it never
  makes the release gate pass.

## Remote and asset rules

- Do not depend on one computer, username, developer, AI account, or chat
  history.
- Use the reviewed private robot asset repository and official public field
  release listed in `project_memory/RECOVERY_GUIDE.md`.
- Never upload credentials, private CAD beyond the approved subset, vendor
  documents, arena copies, or third-party assets without explicit rights.
- Never force-push or delete remote history.

## Release classification

V016-R4 is `PARTIAL_COMPLETION`. It is not a stable release or mentor-approved
version. The physical `base_link` to SLAM planar-frame conversion remains
blocked pending human review. The strengthened asset policy currently blocks
the local external robot-asset symlink layout. Do not start V015.5, enable
autonomy/RL, or merge this branch to `main`.
