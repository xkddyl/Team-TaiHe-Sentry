# V014.1 LiDAR-camera projection validation

## Result

`V014_1_LIDAR_CAMERA_PROJECTION_PASS`

The final 10 kHz RTX LiDAR setting was exercised against the RMUL 2027 3V3
field at zero gimbal, Yaw +/-30 degrees, Pitch +/-5 degrees, combined
Yaw/Pitch, and while the chassis moved.

| View | LiDAR points | Visible projected points |
| --- | ---: | ---: |
| Static | 9953 | 14 |
| Yaw +30 degrees | 9758 | 48 |
| Yaw -30 degrees | 9903 | 183 |
| Pitch +5 degrees | 9968 | 8 |
| Pitch -5 degrees | 9992 | 10 |
| Combined Yaw/Pitch | 9853 | 33 |
| Chassis motion | 10027 | 7 |

All seven raw images and projection overlays are nonblank and each projected
frame contains real changed LiDAR pixels. The natural field has no independent
point-to-pixel labels, so a per-point pixel RMS is not claimed.

## High-speed test

At the final 0.5 m/s setting, the separate fusion acceptance measured about
0.528 m/s steady Ground Truth speed and captured five synchronized projection
frames. Mean visible projection was 9.6 points, maximum 12 in that view.

Frame timestamp differences were 0.10 s. At the measured speed this corresponds
to a 5.28 cm translational uncertainty bound. No deskew is claimed because the
RTX LiDAR does not expose trustworthy per-point timestamps.

## Filtering

- Invalid and non-finite XYZ are removed.
- Points behind the camera are removed.
- Points outside image bounds are removed.
- The depth Z-buffer may remove occluded points.
- No duplicate or synthetic points are inserted.
- Original full-resolution camera output remains available on
  `/sentry/camera/image_raw`.

## Evidence

- `runs/v014_1_fusion/final_projection_10k/RESULT.json`
- `runs/v014_1_fusion/high_speed/RESULT.json`
- `runs/lidar_camera_projection/*_PROJECTION.png`
- `runs/v014_1_fusion/high_speed/HIGH_SPEED_*_PROJECTION.png`
