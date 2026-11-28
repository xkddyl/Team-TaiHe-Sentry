# V014.1 projection optimization

## Changes

1. The RTX LiDAR surrogate `patternFiringRateHz` was raised from 5000 to
   10000 in the V014.1 root USD layer. It produces about 9.9k returns per
   LiDAR frame instead of about 4.9k. A 20 kHz stress candidate produced about
   19.7k returns but reduced throughput more than the selected 10 kHz setting.
2. The fusion queue now drains every newly synchronized cloud in one callback
   instead of at most one cloud.
3. Projection statistics now include processing time, queue depth, receives,
   publications, synchronization rejections and TF failures.
4. The existing single fusion owner and all output topic names are unchanged.
5. No sensor position, orientation, RGB image resolution, or original point
   XYZ was changed.

## Same-pose A/B

| Metric | V014.1 baseline RTX setting | V014.1 optimized |
| --- | ---: | ---: |
| Mean LiDAR returns/frame | 4924.0 | 9900.8 |
| Mean points inside image | 4.90 | 10.45 |
| Mean projection ratio | 0.000994 | 0.001056 |
| Simulation-time fusion rate | 7.50 Hz | 8.94 Hz |
| Mean processing time | 7.96 ms | 10.48 ms |

The raw point count increased about 2.0x and mean same-pose visible points
about 2.13x. Projection ratio remains low because the camera sees only about
6.28% of the LiDAR's sampled solid angle and only actual surface returns count.

## Seven-view regression

With the selected 10 kHz setting, the field/gimbal regression passed:

| View | Returns | Points inside image |
| --- | ---: | ---: |
| Static | 9953 | 14 |
| Yaw +30 degrees | 9758 | 48 |
| Yaw -30 degrees | 9903 | 183 |
| Pitch +5 degrees | 9968 | 8 |
| Pitch -5 degrees | 9992 | 10 |
| Combined Yaw/Pitch | 9853 | 33 |
| Chassis motion | 10027 | 7 |

Some views remain sparse because of real field visibility and FOV overlap, not
because the fusion node is filtering points. No duplicate points are inserted.

## Evidence

- `runs/v014_1_fusion/final_projection_10k/RESULT.json`
- `runs/lidar_camera_projection/*_PROJECTION.png`
- `runs/v014_1_fusion/density_probe/*.json`
- `runs/final/plots/FUSION_COVERAGE_AB.png`
