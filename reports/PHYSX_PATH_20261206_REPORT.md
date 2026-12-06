# 无武装底盘 PhysX 绕障实测报告

本轮取得了新增真实 PhysX 轨迹。两次相同初始条件的短程绕障均为 `PASS_WITH_LIMITS`，不是CPU被控模型结果，也不是实车或RMUL比赛场地验收。

## 基线与代码

唯一工作树 `/home/xkddyl/RoboMaster/Taihe-sentry/sentry`，分支 `fix/v016-night-reliability-20261206`；起始 `03b84928e6308434a18d417825ae88af70765a91`。
协议提交 `c60112d` 在实验前冻结；实际运行代码 `f87a02a7f0c8c6e8b149dc7179a5805a4532adf7`；验收修复代码 `29704d2`。交付提交及bundle校验见仓库外 `../DELIVERY_PHYSX_PATH_20261206.json`。

新增 `tools/physx_path_experiment.py`、`tools/run_physx_path_remote.py`、`config/physx_path_experiment.json`。冻结的运动学与夹具源码未修改。没有重跑90组主矩阵、50组消融或旧49阶段运动学实验；旧MPC延迟失效与人工审核记录保留。

## 实验方法和门限

已有 Isaac Sim 6.0.1 PID69426，通过 isaac-sim-remote 对应的工程认证接口执行。使用独立无武装四舵轮底盘、无限地平面和一个实际碰撞箱体；这是合成静态障碍地图，没有复制原机器人/CAD，没有接ROS或原哨兵执行链。两次trial之间重新打开独立场景；运动中只施加关节驱动目标，不设置底盘位姿或速度。

A*使用已知地图，生成3.40934m几何路径；分段minimum jerk参考时长42.61677s，加4s终点保持、1s静置、2s停车。该教学算法不是MINCO或上游导航栈复现。前馈P控制输入来自实测关节q/dq，经冻结正运动学积分为轮式里程计；已知初始状态为零。PhysX世界位姿只用于独立评价与越界保护，没有反馈给跟踪控制器。无真实定位或传感器输入。

运行前冻结：跟踪RMS≤0.15m，停止后终点误差≤0.10m，倾斜≤5°，采样间隔≤0.1s；实际速度<0.05m/s、实际偏航速度<0.05rad/s且轮目标为零持续≥0.5s；障碍接触数为零。圆包络半径0.52m，规划另加0.15m余量。没有根据结果放宽门限。

## 新增物理证据

证据根目录：`runs/physx_path_20261206/physical_01/`。`samples.jsonl`为原始物理状态，`contacts.jsonl`为PhysX接触回调；`EXECUTION.json`记录运行、阶段和11个layer恢复哈希；`analysis/RESULT.json`为验收；`analysis/trajectory.csv`可独立读取，明确区分参考、实际物理状态和轮里程计。四张GUI截图位于该目录，停止截图在完成物理停车反馈后、timeline停止前取得。

|指标|trial 0|trial 1|
|---|---:|---:|
|状态记录数|2979|2979|
|跟踪记录数|2798|2798|
|跟踪RMS（m）|0.011790|0.011790|
|最大跟踪误差（m）|0.024978|0.024978|
|停止后终点误差（m）|0.024800|0.024800|
|实际轨迹长度（m）|3.421016|3.421016|
|实际峰值速度（m/s）|0.150922|0.150922|
|里程计对真值位置RMS（m）|0.011708|0.011708|
|地面接触记录数|23992|23984|
|障碍接触记录数|0|0|
|全程圆包络碰撞/越界段|0|0|
|连续有效停车反馈（s）|1.983333|1.983333|

每次记录仿真时间0.21667至49.9s，阶段结束49.91667s；两次物理阶段及清理前墙钟132.035s。跟踪采样约60Hz；最大跨阶段间隔0.06667s，来源于GUI截图等待，未插值或填充缺失样本。接触数是回调记录数，不是独立碰撞次数。

两次相同初始条件产生相同物理轨迹数值，是确定性复跑证据，不是独立随机环境样本。没有据此声称普遍鲁棒性、MPC胜出或真实定位导航合格。

## 验收代码整改与测试

独立复核发现新验收器只看tracking末点、未覆盖stop漂移，几何检查仅覆盖tracking，stop回执未绑定样本计数和时间，接触计数把所有非障碍记录归为ground。修复为停止末点评价、全部记录相邻段检查、stop起止/样本绑定，并从原始接触actor重新分类。现有真实数据足以重算，因此没有为修复统计口径再跑整套物理实验。

先保存失败测试 `evaluator_red.stdout`，随后修复；系统Python专项4通过1跳过（缺USD），现有Isaac Python专项5通过0失败0跳过，见 `final_tests.stdout/stderr`。实际场景加载及运行已在上述物理回执中验证。验收重算退出0，见 `analysis.stdout/stderr`。17个冻结地图哈希全部一致，见 `frozen_maps.stdout/stderr`。未改ROS包，沿用172项ROS及9项USD历史合格回执，不将它们算成本轮新执行。

## 场景保护、局限和下一步

原场景为 Sentry_V015_3_RMUL2027_3V3.usda，11个layer内容恢复后哈希全部一致；最终只读probe确认同一PID69426、原stage、timeline停止。未启动第二实例、未关闭鉴权、未修改正式地图。原层快照保留在本机 `original_layer_*.usda`；包含私有CAD，不纳入通用证据归档或Git。

圆包络扫掠只是平面几何检查；PhysX接触回调覆盖物理接触，不能据此证明任意三维场景无碰撞。本次没有动态障碍、随机摩擦/质量、定位延迟、复杂地形或真实RMUL资产导航。截图等待造成积分近似间隔，已经计入最大间隔检查。真实机械轴向、实装参数、物理停车、学生答辩及实机安全仍需人工审核。延迟补偿为后续独立课题，不能再作为物理验证的前置条件。

下一阶段可单独冻结一个有明确区别的物理扰动工况，再采集实际反馈；不改运动学、不扩张依赖、不接哨兵执行链。

## 可复现入口

仓库根目录执行以下离线重算（处理已有真实物理记录，不生成CPU模型轨迹）：

```bash
review_dir=$(mktemp -d)
cp runs/physx_path_20261206/physical_01/{PROTOCOL.json,EXECUTION.json,PLAN.json,samples.jsonl,contacts.jsonl,path.csv} "$review_dir/"
python3 tools/physx_path_experiment.py --analyze "$review_dir"
```

仅在核对现有实例处于停止、原现场可恢复且仍满足本轮隔离实验授权时重跑物理实验：

```bash
python3 tools/gui_link.py run-file --allow-remote-exec --timeout 600 --file tools/run_physx_path_remote.py
```

该入口创建唯一证据目录；通过原实例临时加载无武装夹具，完成后恢复原场景。不要用它代替离线复算。完整源码、归档SHA256、归档逐文件核验和恢复命令见 `../DELIVERY_PHYSX_PATH_20261206.json`；代码bundle不包含私有原场景资产。
