# Chassis Physics Experiment 恢复入口

报告 `reports/CHASSIS_CONTINUOUS_20261206_REPORT.md`；数学分析 `reports/CONTINUOUS_TRAJECTORY_THEORY_20261206.md`；源码与数据恢复见 `../DELIVERY_CHASSIS_CONTINUOUS_20261206.json`。

本轮连续轨迹2次PhysX、5958条状态，限定门限通过，但RMS由0.011790m增至0.038126m，终点误差由0.024800m增至0.063798m。不将低jerk代价当成物理精度改进，不默认替换旧基准。固定运动学与夹具未修改。

首要下一步：冻结120Hz物理子步同步速度/位姿/接触点反馈诊断，调查现有60Hz速度积分与位姿位移不一致；不要先调整半径、摩擦、控制器或归因打滑。现有梯形积分仅改变微米级终点，不解释厘米误差。

PID69426最后确认原stage恢复、11层哈希一致且timeline停止；再次操作必须重新核实。感知暂停、MPC延迟失败与人工门禁保留，不接Sentry自主执行链，不重跑旧大矩阵。数学和真实数据离线复算命令见报告。
