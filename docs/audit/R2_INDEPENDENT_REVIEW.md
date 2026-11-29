# V015.4-R2 独立复核

## 1. 基线与方法

- 原始审计基线：`28111f41dc6aa8cfade3832e3653c2dcae45a761`
- R1 整改提交：`7c8c33a3ded7c2cfa7633ec362b3c10e86cdd071`
- R2 分支：`fix/v015.4-r2-validation`
- R2 没有直接继承 R1 的 `STATIC_FIX_VERIFIED`，而是对源码差异、测试断言、
  ROS 消息回调、地图故障路径和确定性对照输入重新检查。
- 没有启动长距离运动或真实机器人。

## 2. 关键独立发现

### 2.1 物理 base_link 与 SLAM 平面坐标仍不一致

`runs/v014_1_speed/RESULT.json` 的真实姿态四元数（字段原名
`orientation_wxyz`，实际按 ROS `x,y,z,w` 顺序存储）为：

```text
[0.0009222328662872314, 0.709159255027771,
 -0.7050467729568481, -0.0012169883120805025]
```

将局部 `[0,-1,0]` 旋转到世界坐标得到：

```text
[0.0004080474, -0.0058163949, 0.9999831332]
```

因此物理 `base_link` 的底盘上方向约为局部 `-Y`。R1 的
`filter_base_points()` 也明确按该轴过滤地面，见
`ros2_ws/src/sentry_slam/sentry_slam/preprocess.py:77-127`。

但 `SlamNode.on_cloud()` 直接读取 base-frame 点，并用绕世界 Z 的平面位姿转换，
见 `slam_node.py:1684` 之后的 `estimated[:3,:3] @ source.T + translation`。
当前位姿图构造 `pose_from_xyyaw()` 也固定使用 Z-yaw。其数学形式是：

```text
p_world_current = Rz(yaw) * p_base + t
```

物理上应先执行 `base_link -> SLAM planar frame` 固定旋转：

```text
p_slam = R_slam_from_base * p_base
p_world = Rz(yaw) * p_slam + t
```

候选旋转之一（必须人工确认方向与符号）：

```text
R_slam_from_base =
[1  0  0
 0  0  1
 0 -1  0]
```

该矩阵把局部 `-Y` 映射为 `+Z`。当前代码没有该旋转或等价 TF 组合，故
C01/C04 不能关闭。证据：
`runs/v015_4_r2_validation/COORDINATE_CONTRACT_AUDIT.json`。

### 2.2 历史传感器原点不可恢复

152 个正式关键帧均没有 `sensor_origin_base`。仓库中未找到 rosbag2 metadata、
逐关键帧采集时 TF 或机械状态。不能通过当前机械姿态、当前 camera/lidar
TF 或当前关节角补猜。证据：
`runs/v015_4_r2_validation/HISTORICAL_ACQUISITION_EVIDENCE_AUDIT.json`。

### 2.3 R1 测试断言审查

- R1 ICP 已知平移测试使用 `atol=0.015 m`、`rmse<0.02`。真实算法在该解析
  点云上的误差约 `1.8e-16 m`。R2 将断言收紧到 `1e-6 m`，
  属于合理收紧，不是放宽门限。
- R1 地面过滤测试最初把 `[0,0.2,0]` 作为地面样本，但该点先被 0.35 m
  距离门限剔除，测试没有覆盖地面分支。改为 `[0,1,0]` 属于修正测试样本，
  不是修改验收门限。
- R1 的 `planar_condition_ratio` 使用第二大/最大特征值，线状退化可拒绝，
  但平面法向退化仍被接受。R2 新增
  `normal_observability_ratio = λ_min/λ_max` 及对应反例。
- R1 声称 53 项参数一致，但 `profile_enabled` 的 Python 默认值与 YAML
  不一致，且没有进入 R1 关键参数名单。R2 将审计扩展到全部 55 个静态
  源码默认值，并将该参数改为 `false`。

## 3. C01-C13 独立状态

| 项目 | R2 状态 | 独立结论 |
| --- | --- | --- |
| C01 | `FAIL_COORDINATE_FRAME_MISMATCH_BLOCKED` | LiDAR 原点提取正确，但 base->SLAM 坐标轴未闭合 |
| C02 | `PASS` | 全部静态参数与 YAML、运行时快照一致 |
| C03 | `PASS_WITH_LIMITS` | 真实 ROS Odometry/IMU 消息回拨与重复测试通过 |
| C04 | `BLOCKED` | 局部 -Y up 与 SLAM Z-up 平面假设冲突 |
| C05 | `PASS_WITH_LIMITS` | 平面法向退化已拒绝；重复结构仍未解决 |
| C06 | `PASS_WITH_LIMITS` | 同输入积分一致；新同源采集未执行 |
| C07 | `PASS_WITH_LIMITS` | stamp 保留/补齐逻辑通过；采集时刻证明缺失 |
| C08 | `PASS_WITH_LIMITS` | 有界队列计数覆盖；真实积压未运行 |
| C09 | `PASS_WITH_LIMITS` | mono/rgb/rgba/bgra 和 row padding 实际消息测试通过 |
| C10 | `PASS_WITH_LIMITS` | wall-clock watchdog 已加入，离线故障注入通过 |
| C11 | `PASS_WITH_LIMITS` | 四轮 target/actual、GT/PhysX 新鲜度门禁通过离线反例 |
| C12 | `PASS_WITH_LIMITS` | renameat2 原子交换、保存/加载、损坏、迁移和中断测试通过 |
| C13 | `PASS_WITH_LIMITS` | run_id、哈希、不可覆盖和 latest 指针通过 |

## 4. 时间语义

`/tf_isaac_raw` 的 Python producer 未在当前仓库中找到；静态代码仅证明
桥接器不会无条件重写非零 stamp。201.6 s 附近的 `tf_audit/RESULT.json`
只能证明当时树结构可查询，不能证明每个传感器 stamp 等于真实采集时刻。
Ground Truth 由同一 `/clock` 与 TF 输入派生，不能独立证明时间基准。

因此本轮只能说：

- `UNIT_TEST_PASS`：stamp 保留、缺失补齐、陈旧拒绝和 epoch 回拨逻辑。
- `NOT_TESTED`：真实采集时刻同步。
- `PENDING_HUMAN_REVIEW`：Ground Truth 时间独立性。

## 5. 地图与安全

地图保存从 R1 的两个 `os.replace` 改为 `renameat2(RENAME_EXCHANGE)`。
交换前后的任一瞬间，目标目录分别是完整旧版本或完整新版本；不存在逐文件
新旧混用。子进程在交换后立即退出时，目标仍为完整新图，旧图保留在
staging 路径。manifest 现在拒绝非法 schema、绝对/越界路径、尺寸错误、
哈希错误和未登记文件。

安全状态机新增 wall-clock watchdog。轨迹消息完全停止时不再等待下一条
正常消息，而是由循环超时触发 `TRAJECTORY_STREAM_STALE`。停止确认现在
同时要求：

- `fl/fr/rl/rr` 四轮集合完整。
- wheel target 和 wheel actual 均低于门限。
- Ground Truth 与 PhysX 平面速度均低于门限。
- 控制状态和 PhysX 证据时间戳足够新。

## 6. 科研对照

使用同一 5000 点确定性合成输入、同一参数、同一积分臂，对比原始
`28111f4` 与 R1 `7c8c33a`。两者 `log_odds` 和 `occupied/observed`
逐元素相同，SHA-256 相同；R1/R0 wall-time 比为约 0.995，仅表示本机短时
合成 benchmark，不用于宣称全链路性能提升。证据：
`runs/v015_4_r2_validation/COMPARISON_RESULT.json`。

## 7. 结论

R2 发现并修复了 R1 未覆盖的若干软件缺陷，但不能关闭整个核心整改：

- 总体：`V015_4_R2_VALIDATION_PARTIAL_COORDINATE_BLOCKED`。
- 不满足全地图几何与历史重建的验收前提。
- 不宣称动态同步、真实停车或仿真通过。
- 坐标、时间、ICP、安全与科研设计仍需人工复核。
