# V015.2 任务01：RViz2 完整机械模型及舵轮显示修复

## 背景与问题

V015.1 的 RViz 机械显示曾出现云台三角面交错、手写 cylinder visual、
部分舵轮姿态异常。问题是显示资产和相对路径，不影响 PhysX 碰撞、质量、
惯量或真实机械结构。

## 实施

从当前 Isaac Stage 的实际视觉 Mesh 逐 Link 导出，按 body/frame 排除子级
重复 Mesh，保留真实三角面、材质、缩放和局部变换。分别生成高精度和轻量
显示模型，RViz 默认加载轻量模型。原始 11 刚体、10 活动 DOF 未修改。

## 结果

- 状态：`V015_2_ROBOT_VISUAL_EXPORT_PASS`
- Link 数：`11`
- 高精度模型：`/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-2/models/Sentry_V015_2_RobotModel_high.urdf`
- 轻量模型：`/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-2/models/Sentry_V015_2_RobotModel_light.urdf`
- 静态验证：`V015_2_ROBOT_MODEL_RECONSTRUCTION_PASS`
- 高精度最大包围盒误差：
  `4.828e-10 m`
- 轻量几何误差均不超过四个体素。
- 使用实时 `base_link -> Link` TF 的 VTK 离屏渲染：
  `V015_2_ROBOT_MODEL_RENDER_PASS`。

修复前截图继承自 V015.1 原始 RViz 失败回执；修复后截图来自本轮导出的真实
Mesh 与实时 TF。动态视频 `videos/V015_2_ROBOT_MODEL_LIDAR_FIX.mp4` 并列展示
修复前和修复后，以及真实 LiDAR 帧数据回放。

## 证据与限制

- `runs/robot_model/RESULT.json`
- `runs/robot_model/MODEL_VERIFY.json`
- `runs/robot_model/render/V015_2_ROBOT_MODEL_ISO.png`
- `runs/robot_model/render/V015_1_BEFORE_RVIZ.png`

本轮未把渲染截图当作 PhysX 验证；四舵轮运动证据来自独立 PhysX 回执。
