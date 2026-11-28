# LiDAR-camera extrinsic calibration

## Simulation installation truth

The live timestamped TF chain was compared against the CAD-derived simulation
installation matrix:

- Source frame: `mid360_link`
- Target frame: `camera_optical_frame`
- Rotation error: `0.000309 degrees`
- Translation error: `1.267 um`
- Independent simulation-point reprojection RMS: `0.112 px`
- P95: `0.154 px`

The transform is dynamic because the camera follows `pitch_Link`, while the
LiDAR is mounted on `yaw1_Link`. The fusion node therefore queries TF at each
PointCloud2 timestamp instead of publishing a full static LiDAR-to-camera
transform.

Status: `LIDAR_CAMERA_SIM_EXTRINSIC_VALIDATION_PASS`.

## Hardware calibration

No measured physical camera-lens or LiDAR-camera dataset was supplied.
Hardware extrinsic calibration remains `BLOCKED`; the simulation matrix is
`SIMULATION_GROUND_TRUTH`, not `MEASURED_CALIBRATION`.
