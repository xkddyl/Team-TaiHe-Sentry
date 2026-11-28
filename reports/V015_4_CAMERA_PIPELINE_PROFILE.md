# V015.4 工业相机 Writer 与图像吞吐报告

## 1. 结论

本轮状态：`FAIL`。

完整 `HEADLESS_FUSION` 的 1440×1080 原始相机真实新帧频率为
`1.367 Hz`，没有达到冻结的 5 Hz 墙钟门限。CameraInfo 为 `4.766 Hz`，
证明 RenderProduct 和相机图仍在更新，主要吞吐瓶颈位于大图 Writer、
GPU/CPU 数据复制、ROS 2 序列化和 DDS 传输链路，而不是 CameraInfo 频率。

没有通过重复发布旧图像、提高 MP4 FPS 或替换静态画面制造通过。

## 2. 运行配置

- 模式：`HEADLESS_FUSION`；
- 相机原始分辨率：1440×1080；
- 预览和投影分辨率：720×540；
- 相机 Prim tick rate：10 Hz；
- CameraPublisher `frameSkipCount=0`；
- 当前活动 RenderProduct：
  - 1440×1080 工业相机；
  - 1280×720 管理 Viewport；
  - 64×64 RTX LiDAR GMO。

管理 Viewport 已禁用更新，但 RenderProduct 仍存在。未发现第二套 1440×1080
相机 Writer；因此当前问题不是重复创建满分辨率相机 writer。

## 3. 真实吞吐

30 秒实测：

| Topic | 回调 Hz | 独立仿真时间戳 Hz | 重复时间戳 | 最大墙钟间隔 |
|---|---:|---:|---:|---:|
| `/sentry/camera/image_raw` | 1.367 | 1.367 | 0 | 2.259 s |
| `/sentry/camera/camera_info` | 4.766 | 4.766 | 0 | 0.750 s |
| Fusion overlay | 1.667 | 1.000 | 20 | 4.121 s |
| Projection-only | 1.400 | 0.867 | 16 | 4.024 s |
| Sparse-depth | 1.167 | 0.767 | 12 | 4.237 s |
| Fusion stats | 2.433 | N/A | N/A | 3.928 s |

Fusion 处理本身：

- P50 11.642 ms；
- P95 17.162 ms；
- P99 23.192 ms；
- 有效融合频率 2.155 Hz；
- 点云队列深度 23；
- 时间同步拒绝 95 帧。

GPU 实测约 1922 MiB 显存、22% 利用率、52°C。GPU 未接近满载或显存耗尽，
因此不能把原因简单归为“8GB 显存不足”。

## 4. 根因判断

当前最可信的瓶颈排序：

1. 1440×1080 RGB8 图像约 4.67 MB/帧的 GPU 到 CPU 复制和 ROS/DDS 序列化；
2. Isaac ROS2CameraHelper 在 FIFO 中的图像回调/发布；
3. 整机 RTF 与 RTX 渲染调度；
4. Fusion 大图订阅增加 DDS 带宽竞争；
5. SLAM 与 Fusion 同时运行时共享 CPU/GPU。

CameraInfo 明显高于图像帧率，说明 RenderProduct 并非只创建一次或完全停止。
但当前数据仍不能进一步区分 Isaac Writer 内部复制与 DDS 构造的精确耗时，
因为 Writer 内部没有公开的高精度分段回执。

## 5. 已保留约束

- 1440×1080 正式能力未被删除；
- 720×540 仅作为预览、投影和显示产品；
- 720×540 内参由投影缩放显式处理；
- 视频容器 FPS 没有与传感器真实新帧频率混用；
- 旧的约 0.8 Hz 和约 1.09 Hz 历史结果原样保留。

## 6. 未完成测试

- 仅相机 / 仅 LiDAR / 相机+LiDAR 的独立 A/B；
- 独立 720×540 Camera RenderProduct；
- 三次冷启动和五次 Stop/Play；
- 三次 ROS 节点重启；
- 正式 H.264/Jetson 硬件编码对照。

因此不能把当前结果称为相机链路已经优化完成。

## 7. 证据

- `runs/camera_performance/v015_4_full_fusion.json`
- `runs/camera_performance/v015_4_full_fusion_events.csv`
- `runs/camera_performance/V0154_RENDER_PRODUCTS.json`
- `runs/camera_performance/v015_3_during_soak.json`
- `evaluation/camera_throughput.csv`

## 8. 复现

```bash
./START_V015_3_HEADLESS_FUSION.sh
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=57
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
python3 tools/run_v015_2_camera_throughput.py \
  --duration 30 --label v015_4_full_fusion
./STOP_V015_3_ALL.sh
```

## 9. 回退

本轮没有修改生产相机场景、相机内参或覆盖历史配置，无需场景回退。若后续
增加低分辨率独立 RenderProduct，必须通过独立配置文件和启动参数启用。
