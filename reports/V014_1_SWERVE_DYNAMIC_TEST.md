# V014.1 swerve dynamic and safety test

## Result

`V014_1_SWERVE_DYNAMIC_PASS`

The controller now uses a global alignment gate: all four wheel assemblies must
finish steering before wheel torque is applied. A prior per-wheel gate allowed
only part of the modules to drive during a direction change, producing 0.33-
0.42 rad of unintended yaw. With the global gate:

| Phase | Alignment time | Measured response | Yaw change | Four-wheel contact |
| --- | ---: | ---: | ---: | ---: |
| Lateral 0.20 m/s | 2.317 s | 0.655 m | -0.0021 rad | 100% |
| Lateral 0.30 m/s | 2.317 s | 0.461 m | -0.0021 rad | 100% |
| Rotation 0.50 rad/s | 2.300 s | 0.843 rad | 0.843 rad | 100% |
| Composite vx/vy/wz | 1.583 s | 0.792 m / 0.485 rad | 0.485 rad | 80.3% |

The lateral phases use a conservative 0.7 rad/s steering rate. The roughly
2.3 s alignment time is therefore expected for a 90-degree module reorientation
and is published as a controller state instead of being hidden inside motion
time.

Command timeout reached `COMMAND_TIMEOUT_STOPPED` with wheel targets ramped to
zero. Emergency stop reached `EMERGENCY_STOPPED`. The robot stayed upright and
inside the field for all phases.

## Failed attempts retained

The initial dynamic implementation failed because:

1. The old drive acceptance counted steering alignment time as motion time.
2. The per-wheel alignment gate caused asymmetric drive during module
   reconfiguration.
3. The test initially waited for an absolute simulation time that did not
   exist after Stop/Play reset.

Receipts are retained under `runs/v014_1_dynamic/RUN_SUMMARY*.json`.

## Evidence

- `runs/v014_1_dynamic/RESULT.json`
- `runs/v014_1_dynamic/RUN_SUMMARY_ALIGN_READY.json`
- `runs/v014_3v3_drive/RUN_V0141.log` (retained old-profile failure)
