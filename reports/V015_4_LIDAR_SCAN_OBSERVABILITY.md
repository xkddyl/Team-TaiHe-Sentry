# V015.4 MID-360 扫描代理与有效观测调查

## 1. 结论

本轮状态：`PASS_WITH_LIMITS`。

真实运行 Stage 的 MID-360 是
`Mid-360S_RTX_SURROGATE`，不是 Livox 非重复扫描的真实复现。实际 Profile
来自 Stage 上的 `OmniLidar` Prim，而不是配置文件中的期望值。

修改 `numRaysPerLine` 的历史 A/B 已证明不会实质改变实际扫描：

- 500 rays/line：10003.277 点/帧；
- 1000 rays/line：10003.250 点/帧；
- 2000 rays/line：10020.716 点/帧。

因此本轮禁止通过继续提高该属性伪造更高覆盖率，也没有旋转传感器安装位姿。

## 2. 实际扫描 Profile

从活动 Isaac Stage 读取到：

| 参数 | 实际值 |
|---|---:|
| model | `Mid-360S_RTX_SURROGATE` |
| scanType | `ROTARY` |
| numberOfChannels | 40 |
| numLines | 40 |
| numRaysPerLine | 500 |
| patternFiringRateHz | 10000 |
| scanRateBaseHz | 10 |
| elevation range | -7° 至 +52° |
| range | 0.1 至 40 m |
| outputFrameOfReference | SENSOR |
| outputMotionCompensationState | NONCOMPENSATED |
| rayType | IDEALIZED |

## 3. 真实点云统计

本轮从 `/sentry/lidar/points` 实际采集 40 帧，共 395987 点：

- 平均 9899.675 点/帧；
- 有限点比例 100%；
- 0.7 m 内近距点平均比例 4.571%；
- 距离 P05 / P50 / P95 / max：
  `0.702 / 0.913 / 1.742 / 7.024 m`；
- 水平 2° 不重复角覆盖：汇总 159/180 bins，逐帧平均 82.29%；
- 垂直 2° 不重复角覆盖：汇总 27/90 bins，逐帧平均 30.0%；
- 实测仰角 P05 / P50 / P95：
  `+7.784° / +36.764° / +50.576°`；
- 相对传感器坐标的实测点 `z` 范围：`0.0` 至 `0.578 m`。

关键限制：虽然配置的理论仰角从 -7° 开始，当前有效输出没有低于水平面的
环境回波，点云明显偏向上方。这是代理扫描、传感器输出坐标和当前场地观测的
实际组合结果。不能据此直接旋转真实机械安装，也不能宣称真实 MID-360
传播特性。

## 4. 对建图的影响

- 近距离自车及近场点占比不可忽略；
- 垂直有效环境观测只覆盖有限仰角；
- 相同路线重复扫描倾向重复同一墙面和地面足迹；
- 仅增加单帧射线数不会增加新的空间区域；
- 覆盖 90% 冻结区域必须依赖多区域实际通行路线、不同朝向和环境障碍，
  不能只靠参数调优。

## 5. 证据

- `runs/lidar_observability/RESULT.json`
- `runs/lidar_observability/FRAME_STATS.csv`
- `runs/lidar_observability/SENSOR_PRIM_AUDIT.json`
- `runs/lidar_scan_ab/baseline_500.json`
- `runs/lidar_scan_ab/candidate_1000.json`
- `runs/lidar_scan_ab/candidate_2000.json`

## 6. 未做事项

- 没有修改传感器机械安装角；
- 没有把 RTX 输出伪装为 Livox 非重复扫描；
- 没有通过删除难点区域提高覆盖率；
- 没有将代理输出的逐点时间伪造成真实测量时间。

## 7. 复现

```bash
./START_V015_3_HEADLESS_MAPPING.sh
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=57
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
python3 tools/analyze_v015_4_lidar_observability.py --frames 40
python3 tools/gui_link.py run-file \
  --file tools/audit_v014_1_sensor_prims.py \
  --allow-remote-exec
./STOP_V015_3_ALL.sh
```

## 8. 回退

本专项没有修改 Stage 传感器参数或安装变换，无需机械回退。删除新增分析工具
和 V015.4 专项报告即可回到 V015.3 代理配置。
