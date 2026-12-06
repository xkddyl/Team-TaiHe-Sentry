# Swerve Drive Chassis：连续轨迹与物理反馈研究报告

本轮完成全局多段 Trajectory Optimization 数学验证，并取得两次新增 Chassis Physics Experiment。结论为 `PASS_WITH_LIMITS`：连续参考消除了内部强制停车，降低了参考jerk代价，但当前轮里程计反馈下的物理跟踪误差增大。保留两种基准，不把连续方案直接替换成工程默认，也不修改 Swerve Kinematics。

## 基线、代码与实验条件

唯一工作树 `/home/xkddyl/RoboMaster/Taihe-sentry/sentry`，分支 `fix/v016-night-reliability-20261206`；起始提交 `618232c15930bd1ca537446947b8b18dfe33b8e2`，初始工作树干净。物理运行代码 `5be2f9946ddf46d949bb128b50d15bfbe53760f8`；独立反馈与导数分析代码 `b631176`。最终提交及恢复包见 `../DELIVERY_CHASSIS_CONTINUOUS_20261206.json`。

新增 `tools/continuous_trajectory.py` 为固定时间等式约束minimum jerk优化；现有物理runner仅增加显式配置入口、参考类型选择和播放前参考检查。`tools/chassis_feedback_analysis.py`复算真实反馈，`tools/trajectory_math_analysis.py`生成独立导数/代价比较。未改旧运动学、夹具、感知模块或ROS包；未复制上游算法。

相同已知合成地图、起终点、途经点和分段时长；相同理想四舵轮夹具、120Hz物理步、约60Hz观测、控制器参数、摩擦及质量；相同轮里程计反馈与独立PhysX评价。改变参考轨迹会同时改变空间曲线及速度剖面，因此本对照不是“仅某一导数连续性”的单因素因果证明。没有使用原RMUL几何，不能称为比赛场地验收。

冻结协议 `config/chassis_continuous_trajectory.json` 在播放前提交，沿用RMS≤0.15m、终点≤0.10m、倾斜≤5°、间隔≤0.1s、零轮目标且实际速度/偏航速度低于0.05持续≥0.5s等门限。预检最大参考速度0.125592m/s，曲线包络不碰撞；没有降低门限、改变时间分配或调参以适应物理结果。

## 连续轨迹数学成果

详细推导、术语边界、Theta*及MINCO论文入口见 `reports/CONTINUOUS_TRAJECTORY_THEORY_20261206.md`。本轮实际实现固定时间稠密KKT，不是MINCO复现，也不是Minimum Snap。固定端点位置/速度/加速度、内部位置与C2约束，联合优化内部导数；内部最优解达到C4，起止静止保持处只保证C2。

相同总参考时长42.616774s，独立段J3=0.131291851，连续全局J3=0.002071217，单位m²/s⁵；内部连接速度约0.0726–0.1094m/s。`math/MATH.json`、解析导数CSV和 `math/trajectory_derivatives.png` 保存原始计算。独立闭式/差分/Gauss积分校验通过。稠密求解不具有MINCO带状线性复杂度承诺，也未加入舵轮动力学不等式。

## 新增 PhysX 结果

本轮实际目录：`runs/continuous_trajectory_20261206/physical_20261206T085722401587Z/`。共2次、5958条物理状态；运行墙钟138.065s（清理前计时），每次仿真阶段至49.91667s。`samples.jsonl`、`contacts.jsonl`为原始数据，`analysis/trajectory.csv`区分参考、实际物理位置与里程计，`EXECUTION.json`保存运行及恢复证据。四张GUI截图记录各trial开始/实测停车后现场。控制仅施加关节驱动目标，不设置底盘运动位姿，不把Ground Truth输入控制器。

|指标|历史独立段基准|本轮连续轨迹|
|---|---:|---:|
|跟踪RMS（m）|0.011790|0.038126|
|最大跟踪误差（m）|0.024978|0.065794|
|停止后物理终点误差（m）|0.024800|0.063798|
|实际峰值速度（m/s）|0.150922|0.131803|
|里程计对物理位置RMS（m）|0.011708|0.037761|
|物理轨迹长度（m）|3.421016|3.526089|
|轮里程计终点对目标误差（m）|0.001269|0.000309|
|关节FK与车体平移速度残差RMS（m/s）|0.004764|0.010460|
|关节FK与车体偏航速度残差RMS（rad/s）|0.011211|0.018054|
|连续有效停车反馈（s）|1.983333|1.983333|
|障碍接触记录|0|0|

两次连续试验状态数值一致；每次地面接触记录23984条，非障碍/地面其他接触0，几何包络全程无碰撞/越界段。接触计数是回调条数，不是独立碰撞次数。两次相同条件确定性复跑不构成统计总体鲁棒性证明。最大跨阶段采样间隔0.066667s，跟踪段约0.016667s。

`comparison/feedback_comparison.png`比较两类真实轨迹、速度、位置误差和FK残差；只绘trial0避免重合线遮挡，全部trial数据仍保留。数学代价改善但物理误差变大是本轮重要观察，不能用单一“PASS”隐藏。

## 里程计误差分解：已证实与未证实

`comparison/ODOMETRY.json`与逐样本反馈CSV可复算以下结论：

1. 原右端积分逐点重放误差为0，未发现本次记录到实现之间的不一致。旧/新工况改用梯形积分，终点变化分别仅7.63微米和2.81微米。因此“把右端积分换成梯形就能消除厘米级差异”不受现有数据支持；这并不排除60Hz未观测子步造成的混叠。
2. 原工况里程计减物理终点为[+0.022123,+0.011955]m；连续工况为[−0.056681,+0.029566]m。里程计接近目标表示控制器把自身估计调到了目标，不表示真实底盘已精确到达。
3. 即使积分所记录的PhysX世界线速度，与物理位姿位移仍相差17.204mm（旧）和23.943mm（新）。因此不能把全部误差都解释为Swerve Kinematics或轮胎滑动。
4. 连续工况存在更大的关节FK/车体速度残差及航向偏差。最大里程计/真实yaw差约0.035515rad，旧约0.012982rad。`JOINT_DIAGNOSTIC.json`保留原始计算范围。连续工况的转向目标反馈RMS反而更小（0.08073rad对0.20704rad），因此也不能仅凭转向误差大小给出唯一根因。

假设包括物理子步与读数时序、接触求解位置修正、轮地滑动、刚体反馈参考点/接口约定及轮模型有效滚动半径。现有记录未包含每个接触点的相对切向速度，不能直接计算真实滑移率或确认摩擦参数错误。没有为了消除误差修改半径、正逆运动学、摩擦或评价真值。下一步优先做120Hz同步状态/接触点速度诊断，区分采样误差和物理响应，再决定是否需要参数或模型整改。

## 运行恢复与验证

复用现有Isaac Sim 6.0.1 PID69426及isaac-sim-remote技能的认证连接，未启动第二实例。原Sentry场景11个layer内容恢复后哈希一致；最后只读probe确认原stage、同一PID、timeline停止。本轮末段每次有120条真实停车反馈，持续1.983333s。原层备份本机保留，包含私有CAD，不放入通用归档。

专项回归9项通过0失败0跳过，使用现有Isaac Python，见 `final_tests.stdout/stderr`；普通系统Python为8通过1跳过USD，未把跳过算通过。17个冻结地图哈希一致。未改ROS源码，未重复172项历史ROS或旧90/50组CPU矩阵。实际执行及重算日志位于本轮证据根目录；没有构造新的CPU被控模型替代物理轨迹。

人工审核、真实机械/实装标定/硬件停车与实机安全保持待审；感知开发暂停；原MPC延迟失败、箱体接触失败、Isaac崩溃与历史恢复失败记录均未修改。本轮没有新增物理FAIL，但保留相对基准误差恶化，不推导算法普遍优越性。

## 复现

在仓库根目录使用新输出目录：

```bash
python3 -m tools.trajectory_math_analysis --output runs/review_math_unique
python3 -m tools.chassis_feedback_analysis \
  --baseline runs/physx_path_20261206/physical_01 \
  --continuous runs/continuous_trajectory_20261206/physical_20261206T085722401587Z \
  --output runs/review_feedback_unique
```

物理重跑前核对已认证单实例、停止状态及场景恢复条件；使用 `python3 tools/gui_link.py run-file --allow-remote-exec --timeout 600 --file tools/run_chassis_continuous_remote.py`。它会实际播放隔离夹具，不能用于替代离线复算。

代码bundle、当前及必要旧基准原始数据归档、逐文件哈希与恢复入口见 `../DELIVERY_CHASSIS_CONTINUOUS_20261206.json`。尚未完成真实接触滑移归因、物理子步同步诊断、自由时间/动力学约束优化、Theta*实现及MINCO复现。下一阶段先补测量语义，不急于调控制器；延迟补偿继续作为独立课题。
