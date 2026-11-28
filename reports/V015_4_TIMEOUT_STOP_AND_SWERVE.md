# V015.4 底盘超时停车与舵轮安全回归

## 1. 结论

本轮专项状态：`PASS_WITH_LIMITS`。

控制器本身在真实 PhysX/ROS 2 条件下成功执行了：

- 正常零速度停车；
- 发布器停止后的指令超时停车；
- 四轮目标归零；
- 机器人实际平面速度停止；
- 急停状态与四轮零目标。

历史 `timeout_stop=false` 的直接原因是测试判定链存在两个问题：旧测试使用
固定 15 秒墙钟截止时间，没有等待实际 `COMMAND_TIMEOUT_STOPPED` 状态；同时
它把“状态刚出现”误当成“受轮速加速度限制的减速已经完成”。复杂 Stop/Play
和低 RTF 条件下，旧测试可能提前退出，或在第一个超时状态仍含非零轮速目标时
直接判失败。本轮没有为了提高测试结果而修改 0.25 秒控制阈值或减速限制。

本轮尚未完成通信中断、ROS 节点异常终止和控制器进程重启的证据，因此专项
标记为 `PASS_WITH_LIMITS`，而不是完整安全认证。

## 2. 原始问题

历史 V015.3 回执 `runs/v014_1_dynamic/RESULT.json` 中：

- `timeout_stop=false`；
- 其余运动阶段通过；
- 急停阶段通过；
- 时间上最终停车距离的 0.35 m 门限仍保留历史记录。

原测试在发送约 0.4 仿真秒速度后，停止发布，并仅等待 15 秒墙钟寻找
`COMMAND_TIMEOUT_STOPPED`。该等待没有验证仿真时间是否已经推进到控制器
规定的超时点，也没有区分“状态转换未发生”和“测试提前结束”。

本轮第一次重复测试还保留了一个真实的测试失败：
`runs/timeout_stop/run2_FAIL_RESULT.json`。控制器已进入
`COMMAND_TIMEOUT_STOPPED` 且最终实际停车，但测试读取了状态刚出现时的
受限减速目标，而不是减速完成后的最终目标，因此错误报告
`timeout_targets_zero=false`。该失败回执没有删除。

## 3. 实际控制链

`tools/v014_motion_runtime.py` 的控制链如下：

1. `/sentry/cmd_vel` 回调保存平面指令，并记录当前 Isaac 仿真时间。
2. 控制循环计算 `command_age = simulation_time - last_command_sim_time`。
3. `command_age > 0.25 s` 后进入 `COMMAND_TIMEOUT_STOPPED`。
4. 轮速目标按真实加速度限制降至零，转向目标不被用于继续驱动车轮。
5. PhysX 读取实际刚体速度和四轮接触力。

本轮未修改速度上限、轮速加速度限制、转向增益或 0.25 秒超时阈值。

## 4. 修改内容

新增 `tools/run_v015_4_timeout_stop.py`，将安全判定改为：

- 记录真实 ROS 2 控制状态；
- 记录四轮目标与四轮实际角速度；
- 记录 PhysX 根刚体平面速度；
- 记录 Ground Truth 平面速度，仅用于独立评价；
- 等待实际 `COMMAND_TIMEOUT_STOPPED` 状态；
- 状态出现后再等待至少 1.2 仿真秒；
- 要求四轮目标小于 `1e-6 rad/s`；
- 要求最终 PhysX 和 Ground Truth 平面速度均小于 `0.05 m/s`；
- 单独验证正常零速停车和急停。

原始历史回执和旧失败记录没有被覆盖。

## 5. 实际结果

测试场景：

- Isaac Sim 6.0.1；
- ROS 2 Jazzy；
- `HEADLESS_MAPPING`；
- PhysX；
- 正式 RMUL2027 3V3 场地；
- 四舵轮真实关节目标。

关键结果：

| 指标 | 实测 |
|---|---:|
| 配置超时 | 0.25 s |
| 超时状态中的指令年龄 | 0.283333 s |
| 超时状态出现墙钟时间 | 2.203352 s |
| 超时状态四轮目标 | 0 / 0 / 0 / 0 |
| 最终 PhysX 平面速度 | 0.001989 m/s |
| 最终 Ground Truth 平面速度 | 0.000727 m/s |
| 正常零速停车 | PASS |
| 急停四轮零目标 | PASS |

三次独立重复均通过：

| 运行 | 超时状态指令年龄 | 最终四轮目标 | 最终 PhysX 平面速度 |
|---|---:|---|---:|
| 1 | 0.283 s | 0 / 0 / 0 / 0 | 0.001989 m/s |
| 2 | 0.283 s | 0 / 0 / 0 / 0 | 0.000788 m/s |
| 3 | 0.283 s | 0 / 0 / 0 / 0 | 0.000466 m/s |

完整重复性回执：
`runs/timeout_stop/REPEATABILITY.json`。

状态回执中的最后超时状态同时显示：

- `alignment_ready=false`；
- `clamped_applied_twist=[0,0,0]`；
- 四轮接触保持；
- `physx_root_planar_speed_m_s=0.000579`。

## 6. 失败记录

历史 `runs/v014_1_dynamic/RESULT.json` 原样保留。本轮未删除旧
`timeout_stop=false` 记录，也未改写历史测试结果。

本轮新的逐时刻结果位于：

- `runs/timeout_stop/RESULT.json`
- `runs/timeout_stop/TRANSITION_SAMPLES.csv`
- `runs/timeout_stop/run1_RESULT.json`
- `runs/timeout_stop/run2_RESULT.json`
- `runs/timeout_stop/run3_RESULT.json`
- `runs/timeout_stop/REPEATABILITY.json`
- `runs/timeout_stop/run2_FAIL_RESULT.json`

## 7. 已知限制

- 尚未实际切断 DDS 通信链路；
- 尚未在控制器节点异常退出和进程重启后执行完整停车验证；
- 尚未在本轮重新完成全部 0.2–0.5 m/s 运动和 600 秒长测；
- 超时状态中实际轮速存在短时残余，但目标已归零，最终平面速度低于门限；
- 该结果不能替代真实底盘硬件安全认证。

## 8. 复现

```bash
./CHECK_V015_3_STATUS.sh
./START_V015_3_HEADLESS_MAPPING.sh
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=57
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
python3 tools/run_v015_4_timeout_stop.py
./STOP_V015_3_ALL.sh
./CHECK_V015_3_STATUS.sh
```

## 9. 回退

回退时只删除本轮新增测试工具及 V015.4 报告，不修改历史 V015.3 控制代码或
历史失败回执。当前控制器参数的 0.5 m/s 平面速度上限继续冻结。
