# V015.3 Engineering Rules

This project is an isolated derivative of V015.2. Preserve all earlier
candidate trees, original robot CAD, the RMUL2027 arena source assets, and
OpenCalib source assets. Do not write through shared hard links into a frozen
baseline.

## Runtime

- Default to `HEADLESS_MAPPING` for localization and mapping work.
- Use `HEADLESS_FUSION` when camera, LiDAR projection, sparse depth, or
  colored point-cloud outputs are part of the gate.
- Use `HEADLESS_ACCEPTANCE` for automated physical and sensor regression.
- Use `GUI_INSPECTION` only for visual inspection or dedicated recording.
- Never run two full Isaac instances for this project.
- Before stopping or changing modes, send zero planar velocity, zero yaw
  rate, and verify zero wheel targets.
- Stop only processes whose project ownership is proven by PID, cwd, command,
  or the V015.3 PID files.

## Truthfulness

- Motion evidence must come from PhysX and simulation-time Ground Truth.
- Never set the robot world pose during a motion test to manufacture motion.
- Keep Ground Truth out of estimator input, mapping, and loop closure.
- RTX MID-360S is an engineering rotary surrogate unless a verified Livox
  scan model is separately proven. It has no trustworthy per-point timestamp;
  do not claim point-wise deskew.
- Dynamic pixel RMS requires independent point or image correspondence. If it
  does not exist, report `BLOCKED`.
- Real camera/LiDAR/IMU hardware calibration remains `BLOCKED` until hardware
  model and measurement data are supplied.

## Reporting

Every acceptance claim must cite a machine-readable result generated from the
actual run. Preserve failures and rejected candidates. Never replace a failed
threshold, delete anomalous samples, or rewrite a receipt to obtain `PASS`.
Distinguish simulation time, wall time, sensor sampling rate, video container
FPS, and algorithm processing frequency.

Follow `ENGINEERING_REPORT_POLICY.md` for evidence retention, artifact
manifests, cleanup, hashes, and handoff requirements.

## V015.3 Focus

- Diagnose the occupancy update chain per keyframe before extending routes or
  changing thresholds.
- Re-audit RTX depth units, timestamps, intrinsics, pixel coordinates and
  product association before tuning occlusion rejection.
- Save pre- and post-optimization poses plus independent synchronized Ground
  Truth for the same historical keyframes.
- A/B-test scan configurations without silently changing the installed LiDAR.
- Search authorized local engineering directories for original mechanical
  source formats. Never describe exported meshes as source CAD.
- Preserve every prior FAIL, BLOCKED and NOT_TESTED receipt.
