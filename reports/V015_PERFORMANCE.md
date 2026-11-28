# V015 Performance and 600 s Soak

## Result

`V015_600S_SOAK_PASS` with wall duration
`600.0143348310012` s.

Unit tests: `6 passed`.

GPU at finalization: `NVIDIA GeForce RTX 4060 Laptop GPU, 2182 MiB, 8188 MiB, 14 %, 54`.

## Wall-clock rates

- `joint_state`: `21.839` Hz
- `wheel_odom`: `21.838` Hz
- `clock`: `29.098` Hz
- `imu`: `29.096` Hz
- `camera_info`: `3.638` Hz
- `lidar`: `3.597` Hz
- `slam_odom`: `3.582` Hz
- `slam_status`: `3.580` Hz
- `ground_truth`: `29.119` Hz
- `camera`: `0.640` Hz
- `fusion_stats`: `1.782` Hz

## Maximum simulation-time intervals

- `joint_state`: `0.016667` sim s
- `wheel_odom`: `0.016667` sim s
- `imu`: `0.116699` sim s
- `clock`: `0.100000` sim s
- `ground_truth`: `0.033333` sim s
- `camera_info`: `0.200000` sim s
- `lidar`: `0.200000` sim s
- `slam_odom`: `0.300000` sim s
- `slam_status`: `0.300000` sim s
- `fusion_stats`: `3.200000` sim s
- `camera`: `3.100000` sim s

The real-time factor is low under the combined Isaac GUI, RTX camera, LiDAR,
fusion, SLAM and RViz load. Rates are wall-clock observations and do not reuse
old frames. The 5 Hz fusion target remains failed.
