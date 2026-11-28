# V015.1 Headless Performance Comparison

## Result

`HEADLESS_PERFORMANCE_COMPARISON_PASS`. Rates below are wall-clock ROS 2
message rates from 30-second matched probes. They are not simulation-time
rates and the MP4 container FPS is not used.

| Case | GPU avg | RTF | Camera Hz | LiDAR Hz | SLAM Hz | Fusion Hz |
|---|---:|---:|---:|---:|---:|---:|
| A_gui_rviz_slam_fusion | 41.58% | 0.385 | 0.898 | 3.658 | 3.758 | 2.328 |
| B_headless_slam | 7.26% | 0.539 | 0.000 | 5.357 | 5.357 | 0.000 |
| C_headless_slam_fusion | 39.13% | 0.421 | 0.732 | 3.957 | 4.157 | 2.361 |
| D_headless_fusion_monitor | 32.94% | 0.367 | 0.599 | 3.427 | 3.393 | 1.497 |
| E_headless_recording | 38.74% | 0.426 | 0.831 | 3.890 | 3.791 | 2.128 |

## Interpretation

Disabling the industrial camera for `HEADLESS_MAPPING` reduced mean GPU
utilization from `41.58%` in the GUI/fusion case
to `7.26%`, and increased RTF from
`0.385` to `0.539`.
`HEADLESS_FUSION` still pays for the real RTX camera and RTX LiDAR products;
it is not presented as a low-GPU mode.

The latest fusion processing latency in the matched headless-fusion probe was
P50 `13.671472996065859` ms, P95
`18.69661155142239` ms, and P99
`21.681058981193928` ms. Fusion remained below 5 Hz wall time.

The final channel-separated probe measured:

- fusion stats: `2.759204459277268` Hz
- colored point cloud: `2.659474177616644` Hz
- projection overlay delivery: `1.928118778772067` Hz
- projection-only delivery: `1.6621713610104025` Hz
- sparse depth delivery: `1.3629805160285302` Hz
- fusion processing P50/P95/P99:
  `30.721382499905303` /
  `44.27166834720992` /
  `47.178321336978115` ms

Evidence: `runs/headless_performance/RESULT.json`,
`evaluation/headless_performance.csv`, and
`evaluation/headless_performance.png`.
