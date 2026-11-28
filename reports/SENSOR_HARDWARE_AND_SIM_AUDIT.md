# Sensor hardware and simulation audit

## Evidence sources

The source directory `/home/xkddyl/RoboMaster/tool` contains the Hikrobot
MV-CS016-10UM/UC datasheet, USB3 camera manual, Livox Mid-360S product
information, Livox Mid-360S user manual, Mid-360S STEP geometry, and Viewer 2.

| Device item | Actual evidence | Classification |
| --- | --- | --- |
| Camera family | MV-CS016-10UM/UC datasheet | VENDOR_SPEC |
| Camera color variant | UM and UC are both described; no serial evidence | UNKNOWN |
| Sensor | Sony IMX273, 3.45 um pixel, global shutter | VENDOR_SPEC |
| Camera resolution | 1440 x 1080 | VENDOR_SPEC |
| Camera interface | USB3.0 Vision, C-mount | VENDOR_SPEC |
| Lens model | Not present in the supplied files | UNKNOWN |
| Measured hardware K/D | Not present in the supplied files | UNKNOWN |
| LiDAR | Livox Mid-360S | VENDOR_SPEC |
| LiDAR FOV | 360 degrees horizontal, up to 59 degrees vertical | VENDOR_SPEC |
| LiDAR range | approximately 40 m at 10% reflectivity in lowest vertical region | VENDOR_SPEC |
| LiDAR internal IMU | 200 Hz, local offset (11.0, 23.29, -44.12) mm | VENDOR_SPEC |
| LiDAR scan pattern | Vendor non-repetitive pattern | NOT_REPRODUCED |
| RTX LiDAR | Rotary engineering surrogate | ENGINEERING_APPROXIMATION |

## Simulation camera

The live CameraInfo on `/sentry/camera/camera_info` reports 1440 x 1080
pixels in `camera_optical_frame` with:

- fx = 1100.275297150387 px
- fy = 1100.275297150387 px
- cx = 720 px
- cy = 540 px
- plumb_bob distortion coefficients all zero

These values match the active Isaac Camera USD parameters and are classified
as `SIMULATION_GROUND_TRUTH`. They do not constitute a calibration of the
physical camera/lens.

## Sensor installation

- Camera: `/Sentry/Geometry/base_link/yaw1_Link/pitch_Link/camera_link/camera_optical`
- LiDAR: `/Sentry/Geometry/base_link/yaw1_Link/MID360_Mount/mid360_link/MID360_RTX`
- IMU: `/Sentry/Geometry/base_link/yaw1_Link/MID360_Mount/mid360_link/imu_link/imu_sensor`

The camera follows Pitch through `pitch_Link`. The LiDAR and internal IMU
follow Yaw through `yaw1_Link`. The camera-to-LiDAR transform therefore remains
dynamic with Pitch and is queried per LiDAR sample timestamp.

## Limitations

The exact UM/UC camera variant and lens are not established by the available
evidence. Hardware intrinsics and hardware LiDAR-camera extrinsics are
therefore `BLOCKED`, not measured. The simulation uses installation truth and
an ideal pinhole model. The RTX LiDAR does not reproduce the vendor
non-repetitive scan trajectory or trustworthy per-point timestamps.
