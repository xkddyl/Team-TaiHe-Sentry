# Camera intrinsic calibration

## Simulation validation

The live CameraInfo exactly matches `config/camera_intrinsics_sim.yaml`:

| Parameter | Value | Error |
| --- | ---: | ---: |
| Width | 1440 px | 0 |
| Height | 1080 px | 0 |
| fx | 1100.275297150387 px | 0 |
| fy | 1100.275297150387 px | 0 |
| cx | 720 px | 0 |
| cy | 540 px | 0 |

The CameraInfo frame is `camera_optical_frame` and the distortion model is
`plumb_bob` with all coefficients zero. The simulator uses an ideal pinhole
model, so the simulation reprojection RMS and P95 are both 0 px by model
definition.

Status: `CAMERA_INTRINSICS_SIM_VALIDATION_PASS`.

## Hardware calibration

The supplied Hikrobot datasheet describes both `MV-CS016-10UM` monochrome and
`MV-CS016-10UC` color versions. No serial-number, purchase, or lens evidence
uniquely selects one variant, and no lens model or measured calibration file
was found.

Hardware intrinsic calibration is therefore `BLOCKED`. The simulation K must
not be presented as a measured hardware calibration.
