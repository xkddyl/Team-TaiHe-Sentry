# OpenCalib LiDAR–Camera 外参标定

## 结论

- 状态：`OPENCALIB_LIDAR_CAMERA_EXTRINSICS_SIM_PASS`
- 使用 20 组实际四孔板观测；训练 16 组，独立验证 4 组。
- 初值来自 CAD 安装真值，并在求解前施加约 1–2° / 1–2 cm 人工扰动。
- 最终参数由真实 LiDAR 板面点云与真实相机图像 PnP 板面共同约束，不直接复制 USD 安装矩阵。

## 结果

```text
T_camera_optical_from_lidar =
  [0.040458638, 0.999180272, 0.001372153, -0.001892892]
  [0.204534960, -0.009626176, 0.978811926, -0.073647606]
  [0.978022775, -0.039320744, -0.204756759, -0.131142604]
  [0.000000000, 0.000000000, 0.000000000, 1.000000000]
```

- translation: `[-0.0018928915915714627, -0.0736476062821763, -0.13114260408251213]` m
- quaternion xyzw: `[0.5600985568195702, 0.5372783136687748, 0.4371529421959559, -0.45444353382933245]`
- 独立验证板面 RMS：0.004399 m
- 独立验证最差单样本 P95：0.008695 m
- LiDAR 单板平面拟合平均 RMS：0.004146 m
- 相机 PnP 平均 RMS：0.089900 px

## 可观测性与稳定性

- Jacobian rank：6/6。
- Jacobian condition：20.192。
- 优化收敛：`True`，13 次函数评估。
- 五组不同扰动初值均收敛到同一附近解，明细见机器可读结果。

## 与仿真安装真值比较

- 旋转差：0.104164°。
- 平移差：0.003727 m。
- 仿真安装真值只用于验收评价，不参与最终残差计算。

## 边界

- 标定针对云台零 Yaw/Pitch 的静态安装关系；运行时必须结合动态关节 TF 组成最终相对位姿。
- 真实硬件 LiDAR–Camera 外参仍未测量，状态 `BLOCKED`。
- 结果配置：`/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V014-2/config/lidar_camera_extrinsics_opencalib_sim.yaml`。
- TF 链：`/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V014-2/config/lidar_camera_tf_chain_opencalib.yaml`。
