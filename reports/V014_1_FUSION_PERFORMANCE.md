# V014.1 fusion and system performance

## Final 30 s sample

| Topic | Wall-clock rate |
| --- | ---: |
| `/clock` | 31.85 Hz |
| JointState | 24.13 Hz |
| IMU | 31.75 Hz |
| TF | 30.52 Hz |
| LiDAR | 3.89 Hz |
| Colored PointCloud2 | 2.50 Hz |
| 2D projection image | 2.50 Hz |
| Camera | 0.70 Hz |

GPU peak was 2552/8188 MiB. Isaac RSS peak was about 9.96 GiB, available
system memory remained above 16.5 GiB, and the Isaac process peaked near 477%
CPU across multiple cores.

## Final 600 s long run

Wall-clock rates over 601.8 s:

| Topic | Rate |
| --- | ---: |
| Camera | 4.663 Hz |
| LiDAR | 3.533 Hz |
| IMU | 20.917 Hz |
| JointState | 20.864 Hz |
| Wheel odom | 20.864 Hz |
| Colored cloud | 2.117 Hz |
| 2D projection | 2.117 Hz |
| TF | 20.916 Hz |
| Clock | 20.912 Hz |

Maximum JointState gap was 0.414 s. All message counts stayed positive, no NaN
or joint schema changes occurred, and four-wheel contact was present in 89.4%
of control samples.

## 5 Hz target

`FAIL`

The requested wall-clock 5 Hz fusion target was not reached. Camera rendering
is the first sensor bottleneck, and fusion output cannot be expected to exceed
its valid image supply. The node does produce simulated-time fusion above
5 Hz, and queue draining was improved so multiple distinct LiDAR frames can
use the nearest valid camera frame, but those are not represented as
independent camera captures.

No image duplication, frame relabeling, or artificial high-frequency resend was
used.

## Evidence

- `runs/v014_1_fusion/PERFORMANCE_10K.json`
- `runs/v014_soak_final/RESULT_FINAL_PASS.json`
- `runs/v014_1_fusion/high_speed/RESULT.json`
- `runs/final/plots/FUSION_RATES.png`
