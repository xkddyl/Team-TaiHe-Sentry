# V015.2 任务14：综合回归与验收

## 综合状态

`PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION`

## 已通过的实际门禁

- 600 s 全传感器分段运动长测：`V015_2_600S_SEGMENTED_MOTION_SOAK_PASS`，墙钟
  `601.514746195` s，真实路径 `40.79086805699569` m。
- 严格 TF：`V015_2_DYNAMIC_SYNC_VALIDATION_PASS`，产品时间戳最大离散
  `0.20000000000000284` s。
- 历史位姿图：`V015_2_POSE_GRAPH_OPTIMIZATION_PASS`，150 个历史关键帧被更新。
- 主动关机与资源释放：`V015_2_SHUTDOWN_AND_RESOURCE_RELEASE_PASS`。
- 真实 Headless 雷视视频：`V015_2_FUSION_VIDEO_PASS`；容器 FPS 与真实传感器帧率
  分开记录。
- 数据回放视频：`V015_2_DATA_REPLAY_VIDEO_PASS`。

## 未通过

- 全场地覆盖率、时间匹配率和 ATE：FAIL。
- 5 Hz 相机墙钟新帧：FAIL。
- 动态投影像素真值：BLOCKED。
- 物理遮挡精度/泄漏：FAIL。
- 横移/旋转/复合控制专项：FAIL。

未删除或重写失败回执，未在失败后降低冻结门槛。
