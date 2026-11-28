# OpenCalib 仿真相机内参标定

## 结论

- 状态：`OPENCALIB_CAMERA_INTRINSICS_SIM_PASS`
- 数据：真实 Isaac RTX 图像 32 组；训练 26 组；独立验证 6 组。
- 选择模型：`ideal_zero_distortion`。

## 求解结果

- fx = 1099.988267098
- fy = 1100.075148212
- cx = 719.222148186
- cy = 540.289836987
- D = [0.0, 0.0, 0.0, 0.0, 0.0]
- 独立验证 RMS = 0.065577 px
- 独立验证 P95 = 0.118919 px
- 独立验证最大误差 = 0.242298 px

## 与仿真真值比较

- 真值 fx=fy=1100.275297150387，cx=720.000，cy=540.000。
- fx 绝对误差 0.287030052 px。
- fy 绝对误差 0.200148938 px。
- cx 绝对误差 0.777851814 px。
- cy 绝对误差 0.289836987 px。

## 模型对照

| 模型 | 训练 RMS px | 验证 RMS px | 验证 P95 px | 验证最大 px |
|---|---:|---:|---:|---:|
| `ideal_zero_distortion` | 0.072981 | 0.065577 | 0.118919 | 0.242298 |
| `five_parameter_distortion` | 0.072737 | 0.065975 | 0.115131 | 0.240972 |

## 稳定性

- 六折 fx 标准差 0.693701 px。
- 六折 fy 标准差 0.663317 px。
- 六折 cx 标准差 0.156336 px。
- 六折 cy 标准差 0.302690 px。

## 边界

- 本结果来自仿真 RTX 图像，不等同于真实工业相机硬件标定。
- 真实相机黑白/彩色型号、镜头畸变和噪声仍为 `BLOCKED`。
- 原始图像和角点：`/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V014-2/calibration/datasets/intrinsics/session_001`。
- 机器可读结果：`/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V014-2/runs/opencalib_intrinsics/RESULT.json`。
