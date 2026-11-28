# V015.2 任务07：相机 Writer 与图像吞吐

## 结果

`V015_2_CAMERA_REGRESSION_FAIL`。

已实际完成：

- 3 次冷启动
- 5 次 Stop/Play
- 3 次 ROS 节点重启

全部 11 个探针都收到真实且时间戳唯一的相机帧，没有把 CameraInfo 或重复旧帧
计为新图像。

- 最低新帧率：`0.49959905382368125` Hz
- 平均新帧率：`1.090389048951124` Hz
- 最高新帧率：`1.3996101022161895` Hz

冻结的 5 Hz 墙钟新帧目标全部 FAIL。继续保留 1440×1080 原始能力和
720×540 预览；投影明确使用 OpenCalib K/D，运行时 CameraInfo 只用于一致性
检查，最大差值 `0.777852 px`，容差 `1.0 px`。

证据：`evaluation/camera_throughput.csv`、
`runs/camera_performance/REGRESSION_RESULT.json`。
