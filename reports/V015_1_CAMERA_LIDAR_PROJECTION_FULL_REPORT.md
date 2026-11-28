# V015.1 Complete LiDAR-to-Camera Projection

## Architecture

The fusion node consumes the real RTX industrial image, CameraInfo, and RTX
LiDAR PointCloud2. It performs two timestamped TF lookups in `odom`:

```text
T_camera(t_image)_from_lidar(t_lidar) =
  T_camera(t_image)_from_odom * T_odom_from_lidar(t_lidar)
```

The calibrated camera-from-LiDAR correction is applied after the dynamic
chain. `odom` is used as the short-baseline reference because it is continuous
for frame-level compensation; `map` can jump during loop correction and is
not used for this local transform.

## Projection math and filtering

For camera-frame points with positive depth, the node uses the runtime
CameraInfo pinhole model and distortion coefficients. The funnel is:

finite XYZ → range → self region → positive depth → image frustum → pixel
Z-buffer with a 2-pixel grid and 0.20 m depth tolerance → RGB sampling.

The original 1440x1080 image and original LiDAR XYZ remain inputs. Projection
and preview outputs are 720x540; the original image geometry is not changed.

## Calibration used at runtime

- fx/fy: `1099.98826709795 / 1100.0751482119642`
- cx/cy: `719.222148186272 / 540.2898369874051`
- D: five zero coefficients
- Runtime max K error vs file: `0.7778518137280344` px
- Runtime K tolerance: `1.0` px
- Extrinsic translation: `[-0.0018929, -0.0736476, -0.1311426]` m
- Extrinsic quaternion xyzw: `[0.5600986, 0.5372783, 0.4371529, -0.4544435]`
- Extrinsic validation RMS: `0.004399 m`

## Outputs

The node publishes the raw camera, depth-colored overlay, projection-only image,
32FC1 sparse depth with NaN invalid pixels, valid-depth mask, colored 3D cloud,
camera-visible 3D cloud, preview image/CameraInfo, and full filter/latency/
calibration statistics. The colored cloud preserves XYZ and marks uncolored
points with zero RGB.

## 15-state validation

| State | Raw | Front | In image | Occluded | Visible | Ratio | Image/LiDAR dt s | Product spread s | Fusion Hz |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 01_static_zero | 9988 | 2445 | 12 | 0 | 12 | 0.1202% | 0.100 | 0.200 | 1.954 |
| 02_yaw_positive | 9812 | 1963 | 63 | 0 | 63 | 0.6423% | 0.100 | 0.100 | 1.884 |
| 02b_yaw_positive_limit | 8908 | 2128 | 92 | 0 | 92 | 1.0334% | 0.100 | 0.100 | 2.030 |
| 03_yaw_negative | 9104 | 3423 | 528 | 0 | 528 | 5.8022% | 0.100 | 0.000 | 1.941 |
| 04_pitch_positive | 9483 | 4135 | 1083 | 0 | 1083 | 11.4241% | 0.100 | 0.100 | 1.823 |
| 05_pitch_negative | 8710 | 2724 | 12 | 0 | 12 | 0.1379% | 0.000 | 0.100 | 1.798 |
| 06_yaw_and_pitch | 9838 | 3461 | 410 | 0 | 410 | 4.1679% | 0.100 | 0.000 | 1.799 |
| 07_chassis_forward_0p2 | 9947 | 2389 | 12 | 0 | 12 | 0.1207% | 0.000 | 0.200 | 1.688 |
| 08_chassis_forward_0p3 | 9846 | 2418 | 8 | 0 | 8 | 0.0813% | 0.100 | 0.100 | 1.673 |
| 09_chassis_forward_0p4 | 9616 | 2455 | 9 | 0 | 9 | 0.0937% | 0.100 | 0.100 | 1.747 |
| 10_chassis_forward_0p5 | 9584 | 2511 | 16 | 0 | 16 | 0.1671% | 0.100 | 0.200 | 1.724 |
| 11_chassis_lateral | 9546 | 2477 | 36 | 0 | 36 | 0.3775% | 0.100 | 0.000 | 1.646 |
| 12_chassis_rotate | 9519 | 2486 | 20 | 0 | 20 | 0.2103% | 0.100 | 0.200 | 1.681 |
| 13_combined_motion | 9598 | 2556 | 19 | 0 | 19 | 0.1982% | 0.100 | 0.100 | 1.661 |
| 14_final_safe_zero | 9472 | 2462 | 19 | 0 | 19 | 0.2007% | 0.100 | 0.000 | 1.690 |

- Visible points: min `8`, median
  `19`, max
  `1083`.
- Maximum image/LiDAR timestamp difference:
  `0.10000000200000159` s.
- Maximum product timestamp spread:
  `0.20000000000000284` s.
- Visible-point image color sampling failure rate:
  `0.0`.
- Final command and wheel targets returned to zero.

The static zero view increased from the prior same-pose optimized projection
ratio `0.1056%` to `0.1202%`, a relative change of
`13.84%`. The expanded view matrix has median
ratio `0.2007%` and maximum
`11.4241%`. These numbers are not
generalized to all poses because overlap depends on the real camera/LiDAR
mounting and field geometry.

## Dynamic errors

Frame-level synchronization and coordinate-chain behavior were tested while
the chassis moved at commands up to 0.5 m/s, laterally, rotated, and while
Yaw/Pitch moved. The fusion stats recorded cumulative TF warmups, transient
retries, clamped latest-common-time lookups, and abandoned frames; these are
retained rather than reported as zero.

Dynamic pixel RMS and independent occlusion error are not claimed:

- Dynamic pixel RMS: `BLOCKED` (no independent point-level image truth).
- Physical occluder cross-check: `FAIL` (no trustworthy correspondence set).

## Performance

The matched headless-fusion probe measured camera
`0.732 Hz`, LiDAR
`3.957 Hz`, SLAM
`4.157 Hz`, and new fusion products
`2.361 Hz` wall time. The 5 Hz fusion target is
`FAIL`.

The final channel-separated probe measured colored-point publication
`2.659474177616644` Hz,
overlay image delivery
`1.928118778772067` Hz,
and projection-only image delivery
`1.6621713610104025` Hz.
Best-effort DDS delivery can be below the node's publication rate; the raw
masked statistics are therefore reported separately rather than treating a
dropped subscriber callback as a missing projection.

## Monitor and evidence

The lightweight monitor displays raw, overlay, projection-only, and sparse
depth modes with display-only alpha/radius controls. Closing it leaves the
fusion node and SLAM running.

- `runs/v015_1_dynamic_fusion/session_002/RESULT.json`
- `runs/lidar_camera_projection/RESULT.json`
- `runs/headless_validation/CAMERA_MONITOR_CLEAN_FINAL.png`
- `videos/V015_1_HEADLESS_CAMERA_LIDAR_FUSION_FINAL.mp4`
- `runs/headless_validation/VIDEO_VALIDATION.json`
