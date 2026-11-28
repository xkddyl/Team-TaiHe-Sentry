# OpenCalib 动态雷视融合验收

## 结论

状态：`DYNAMIC_FUSION_CAPTURE_COMPLETE`

共完成 10 个实际 PhysX/RTX 状态：

1. 静止零位。
2. Yaw 正转。
3. Pitch 正转。
4. Pitch 反转。
5. Yaw 与 Pitch 同时运动。
6. 底盘前进。
7. 底盘横移。
8. 底盘原地旋转。
9. 底盘与云台复合运动。
10. 最终安全零指令。

最终命令已清零，机器人保持安全静止。

## 实测指标

- 有效投影点：249–395 点/帧。
- 有效投影比例：2.515%–3.851%。
- 图像–LiDAR 时间差：0–0.100 s。
- TF 失败：0。
- 融合处理均值最差：53.43 ms。
- 融合处理 P95 最差：74.07 ms。
- Yaw 实测转角：约 0.350 rad。
- Pitch 实测转角：约 ±0.120 rad。
- 稀疏深度与彩色点云随每次状态同步输出。

## 时空补偿

融合对每个样本分别查询：

```text
T_C(t_image)_from_L(t_lidar)
=
T_C(t_image)_from_W * T_W_from_L(t_lidar)
```

没有假设 LiDAR 与图像在同一时刻。当前 RTX LiDAR 代理没有可信逐点时间，因此只声明帧级运动补偿，不声明逐点去畸变。

## 投影误差说明

静态 OpenCalib 独立外参验证板面 RMS 为 4.399 mm。动态场景缺少独立逐点对应的图像真值，因此没有虚构像素 RMS；动态正确性由真实投影图、TF 零失败、同步差、Yaw/Pitch 实测角、点云图像几何一致性和复合运动样本共同评价。

## 性能权衡

原始工业相机图像保持 1440×1080。由于 1440×1080 投影图和全分辨率 32F1 深度图在 Fast DDS 下出现大消息拥塞，显示/融合副本改为 720×540，并提供缩放后的 CameraInfo。原始图像、原始 LiDAR、三维彩色点云未降采样。

## 证据

- 结果：`runs/dynamic_fusion/session_002/RESULT.json`
- 每个状态的 `overlay.png`
- 每个状态的 `sparse_depth.npy`
- 每个状态的 `colored_points.npy`
- 每个状态的 `snapshot.json`

