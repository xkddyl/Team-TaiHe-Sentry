# V014-3V3 sensor validation

The field sensor run verified:

- RGB camera: 1440 x 1080, nonblank frames at all tested gimbal poses.
- CameraInfo: `camera_optical_frame`, matching 1100.275 px focal lengths.
- MID-360S RTX surrogate: approximately 4.8k to 5.0k returned points per
  frame, 0.4 m to about 7.1 m observed range in the sampled field views.
- IMU: finite angular velocity and linear acceleration near earth gravity.
- TF: both `/tf` and `/tf_static` present; the complete camera, LiDAR, IMU,
  Yaw, and Pitch chain was observed.
- Colored cloud: non-empty XYZ retained and non-black RGB pixels observed.
- 2D projection: depth-colored LiDAR points visible on the captured image.

The hardware documents establish the MV-CS016-10UM/UC family, IMX273 sensor,
1440 x 1080 resolution, 3.45 um pixels, and global shutter. They do not uniquely
establish UM versus UC or the installed lens. Hardware calibration is therefore
not claimed.

Evidence:

- `runs/v014_3v3_sensors/RESULT.json`
- `runs/lidar_camera_projection/RESULT.json`
- `reports/SENSOR_HARDWARE_AND_SIM_AUDIT.md`
