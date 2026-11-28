# V014-3V3 integration acceptance

## Integrated result

The official RMUL 2027 3V3 field and the complete Sentinel are loaded in one
Isaac Sim stage. The field remains referenced from its original location and
has not been edited. V013, V014, and the field source files remain untouched.

Implemented chain:

- Four-swerve PhysX driving with 11 rigid bodies and 10 active DOFs.
- One center Yaw and one Pitch joint under ROS 2 control.
- RTX camera, RTX MID-360S engineering surrogate, and PhysX IMU.
- Dynamic TF from the timestamp bridge.
- Camera-colored PointCloud2.
- Timestamp-matched LiDAR projection onto the camera image.
- RViz2 RobotModel, raw/colored clouds, camera image, and depth-colored
  projection image.

## Layer status

| Gate | Status | Evidence |
| --- | --- | --- |
| Official field asset | PASS | `runs/v014_3v3_field_audit/RESULT.json` |
| One integration PhysicsScene | PASS | `runs/v014_3v3_static/RESULT.json` |
| Four-wheel static contact | PASS | `runs/v014_3v3_static/RESULT.json` |
| Field driving and safety | PASS | `runs/v014_3v3_drive/RESULT.json` |
| Camera/LiDAR/IMU/TF streams | PASS | `runs/v014_3v3_sensors/RESULT.json` |
| Simulation camera intrinsics | PASS | `runs/camera_calibration/RESULT.json` |
| Simulation LiDAR-camera extrinsic | PASS | `runs/lidar_camera_calibration/RESULT.json` |
| Dynamic LiDAR projection | PASS | `runs/lidar_camera_projection/RESULT.json` |
| Colored 3D point cloud | PASS | projection capture and RViz evidence |
| Measured hardware calibration | BLOCKED | camera color variant and lens unknown |

The correct overall wording is
`V014_3V3_SIM_FUNCTIONAL_PASS_WITH_HARDWARE_CALIBRATION_BLOCKED`.
It is not a measured hardware calibration certificate.

## Ramp limitation

The field approach to the central raised area did not encounter an elevation
change on the selected lateral approach (`z` delta approximately -0.003 mm).
The robot remained upright, but a ramp traversal pass is not claimed.
