# V014-3V3 performance

## Measurement environment

- Ubuntu 24.04
- Isaac Sim 6.0.1
- ROS 2 Jazzy
- NVIDIA RTX 4060 Laptop, 8188 MiB
- 30 s full-sensor sample plus a separate 600.7 s soak

## Resource sample

| Metric | Result |
| --- | ---: |
| Peak GPU memory | 2490 MiB / 8188 MiB |
| Peak GPU utilization in sample | approximately 57% |
| Peak Isaac RSS | 8745.6 MiB |
| Current disk free after evidence capture | approximately 352 GiB |

The GPU memory result leaves substantial headroom for the current scene.
Display DPMS state must still be checked when diagnosing low render rates.

## Topic rates

The 30 s sample measured:

| Topic | Rate |
| --- | ---: |
| `/clock` | 34.48 Hz |
| JointState | 25.86 Hz |
| IMU | 34.45 Hz |
| TF | 34.45 Hz |
| LiDAR | 4.26 Hz |
| Colored cloud | 2.83 Hz |
| Projection image | 2.76 Hz |
| Camera | 0.70 Hz |

The camera value in this short window was much lower than the 600 s soak. The
soak measured 4.696 Hz camera, 3.614 Hz LiDAR, 20.97 Hz IMU/TF, 2.207 Hz
colored cloud and 2.191 Hz projection image. The discrepancy is preserved
rather than hidden; it is consistent with short-window rendering variation or
display throttling and requires DPMS/runtime context in future comparisons.

## Stability

The 600.709 s soak observed 12,606 JointState and wheel-odometry messages,
2,821 camera frames, 2,171 LiDAR frames, 12,597 IMU messages, 1,326 colored
clouds and 1,316 projection images. No non-finite feedback was observed,
JointState always contained 10 named joints, and the midpoint emergency stop
set all wheel targets to zero.

Lidar and camera rates are not forced to an artificial common frequency.
Temporal matching is reported separately in
`reports/TEMPORAL_ALIGNMENT_VALIDATION.md`.
