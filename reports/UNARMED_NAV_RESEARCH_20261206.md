# 通用导航源码与论文研究（2026-12-06）

本次仅研究几何搜索、时间轨迹和跟踪的数学及软件接口。没有构建参考工程、复制其控制链、连接设备或操作 Isaac。研究状态为 STATIC_VERIFIED（所列源码路径），运行性能与整链适用性为 NOT_TESTED。固定来源见 `runs/kinematics_nav_20261206/research/SOURCES.json`。

## 1. 固定版本与许可边界

|来源|固定 SHA|本轮证据|许可范围|
|---|---|---|---|
|[PB nav](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav/tree/8b23e297279a1eebba2f7a72659f2cd9e25c8c22)|8b23e297279a1eebba2f7a72659f2cd9e25c8c22|本机 clone remote/HEAD、已跟踪文件无修改|根 Apache-2.0，子模块分别核查|
|[PB ws](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_ws/tree/5faf964b121642d1c8d22dcabf683a13158c2351)|5faf964b121642d1c8d22dcabf683a13158c2351|GitHub commit、dependencies.repos|根许可本轮未核实，不授权复用|
|[TDT](https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/tree/b85e90df6dda5dba9345fde92122e0e5337b8b24)|b85e90df6dda5dba9345fde92122e0e5337b8b24|GitHub commit、算法源文件、LICENCE|根 MIT，第三方另算|
|[BIT](https://github.com/Walker152/navi_minco_bit/tree/8288b7520ecb635bb27f16b0d49e3cf304f37a72)|8288b7520ecb635bb27f16b0d49e3cf304f37a72|本机 clone remote/HEAD、已跟踪文件无修改|根 Apache-2.0 不覆盖全部嵌入代码|

PB nav 本机路径为 `/home/xkddyl/RoboMaster/open_source_research/v016_references/pb2025_sentry_nav`；BIT 为 `/home/xkddyl/RoboMaster/open_source_research/sentry_four_repos_20261102_trtjs2qe/repos/A_BIT`。本机 PB 子模块未初始化，控制器按 gitlink `b542c5794b91fba2bb3fe2cbdc72fcf854fedb1a` 在线读取，没有用其他 clone 的 HEAD 冒充此版本。TDT/ws 本轮未找到可核实本机 clone，采用固定远端来源。

BIT `src/navigation/minco_planner/include/traj_opt/minco.h` 同时保留 SUPER LGPL-3.0-or-later 与 Wang 原始 MIT 声明；planner/package.xml 仍为 TODO License declaration；controller/package.xml 为 Apache-2.0，但内嵌 qpOASES 为 LGPL-2.1；`src/ros_interfaces/package.xml` 声明 GPL 3.0。不能根据根许可证整体复制。TDT `LICENCE` 为 MIT（2026 Rongxuan Ye、BoLin Li）；OSQP/OsqpEigen/Eigen 需另行审查。此次没有复用代码。

## 2. 源码证实的模块分工

|路线|几何搜索|时间轨迹|跟踪/求解|接口与证据|
|---|---|---|---|---|
|PB 固定仿真配置|Nav2 ThetaStarPlanner|该配置不证明存在 MINCO 时间轨迹|OmniPidPursuitController|nav2_params.yaml 配置 GridBased/FollowPath；路径为 nav_msgs/Path|
|TDT 通用算法库|YAstar::search；KinodynamicAstar::search|MinimumSnap::solve、trapezoidalTimeAllocation、generateQ、generateA、closeSolver、osqpExecute|轨迹优化库，不是经本轮证实的 ROS 跟踪器|栅格/分辨率/原点、起终点或速度输入；点列/多项式解输出|
|BIT|SmacPlanner2DSimple::createPath|MINCO_S3NU、MincoOptimizer::optimize；独立 yaw 优化|MpcSolver::buildCondensedQP/solve；MincoMpcController::computeVelocityCommands|MapQueryInterface、内部轨迹，/opt_path 自定义消息，插件返回速度|

PB 配置具体为 `pb2025_nav_bringup/config/simulation/nav2_params.yaml` 的 `nav2_theta_star_planner/ThetaStarPlanner`、`nav2_smoother::SimpleSmoother`、`pb_omni_pid_pursuit_controller::OmniPidPursuitController`。这是配置证据，不是本轮实际加载插件的运行证据；外部 Nav2 Theta* 源码版本未单独固定。
[控制器源码](https://github.com/SMBU-PolarBear-Robotics-Team/pb_omni_pid_pursuit_controller/blob/b542c5794b91fba2bb3fe2cbdc72fcf854fedb1a/src/omni_pid_pursuit_controller.cpp) 的 computeVelocityCommands 调用 transformGlobalPlan、getLookAheadPoint，并用 move_pid_/heading_pid_->calculate；这支持“几何路径前视点加 PID”描述，不能称为 MPC。

[TDT 源码](https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/tree/b85e90df6dda5dba9345fde92122e0e5337b8b24/src) 中 YAstar 管理地图、代价、掩码及简化路径；KinodynamicAstar::stateTransit 使用 p'=p+vΔt+½aΔt²、v'=v+aΔt，搜索键量化位置与速度。这不同于仅在二维网格上的几何 A*。MinimumSnap 是可配置导数阶数的多项式问题，不能仅凭类名断言所有调用都是四阶 snap：README 示例 6 个系数、导数阶数 3 对应五次多项式 minimum jerk。固定源码存在归一化时间与两种求解路径；不应将其称为 MINCO 实现。源码引入 ranges/span 等，README 的 C++11 叙述不足以证明当前编译要求，本轮未构建确认。

BIT 路径均相对仓库：`src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp` 的 createPath 验证地图存在、大小和起终点边界；`include/traj_opt/minco_optimizer.hpp` 构造 MINCO_S3NU，使用 L-BFGS 相关实现。该 planner 的 `src/minco_core/minco_planner.cpp::createPlan` 只是设置目标供 FSM 处理，不能将其返回 nav_msgs/Path 直接当完整执行时序。
`src/ros_interfaces/msg/minco_traj/MpcPositionCommand.msg` 含 header、PositionCommand[]、mpc_horizon、command_flag；发布 /opt_path 处为 minco_planner.cpp:532，优化轨迹发布调用约1283行。读取 PositionCommand 的具体时间约定、重规划替换、消息新鲜度仍需要独立端到端验证。

BIT `src/navigation/minco_controller/src/mpc_solver.cpp::buildStepModel` 明确 A=I、B=Δt I，状态预测使用 [x,y,yaw]，控制 [vx,vy,omega]；并非含轮胎接触/转向惯量的动力学 MPC。MpcSolver::solve 将 condensed QP 交给 qpOASES；mpc_types.hpp 的速度变量为 map 系，插件再转换到 base_link。具有该控制模型不证明任何特定四舵轮机构能跟上命令。

## 3. 几何 path 与时间 trajectory 的区别

几何路径 p(s) 只给出空间顺序；时间轨迹 p(t)=p(s(t)) 还规定到达时刻与导数。即使 nav_msgs/Path 含 header，也不能据此推导每点具有可执行的时间参数。速度与加速度分别为 p_s·s_dot 与 p_ss·s_dot²+p_s·s_ddot；相同曲线更快运行可能违反加速度、转向速率或接触约束。

分段多项式 p_i(t)=Σ c_ik t^k，t∈[0,T_i]，常见目标为 Σ∫||p_i^(s)(t)||²dt，配合端点、段间连续性与安全约束。固定时间和线性约束可形成 QP；同时优化 T_i 和几何/动态非线性约束通常成为非凸优化。五次 s=3 对应 jerk，七次 s=4 对应 snap；需要依据实际导数阶数判断。

## 4. 论文依据与复杂度边界

- [Theta*: Any-Angle Path Planning on Grids](https://arxiv.org/abs/1401.3843)（JAIR 2010，arXiv 后续存档）：在栅格搜索中允许视线可达父节点连接。Basic Theta* 不保证连续空间真正最短路径。普通有限图 A* 在标准二叉堆及相应假设下有 O((V+E)log V) 图操作量级；Theta* 还承担视线检查成本，不能将每次扩展视作固定开销。
- [Geometrically Constrained Trajectory Optimization for Multicopters](https://arxiv.org/abs/2103.00190)，Wang 等，T-RO 2022，DOI 10.1109/TRO.2022.3160022：MINCO 将中间点与段时间映射为最小控制努力轨迹，固定多项式阶数下可利用带状结构进行线性规模运算和梯度传播。O(N) 是表示与相应计算步骤的性质，不是整个非线性避障优化含迭代次数的无条件总复杂度；论文飞行器结果不能作为地面车接触与安全证明。
- [qpOASES 论文](https://publications.syscop.de/Ferreau2014.pdf)，Ferreau 等，2014，DOI 10.1007/s12532-014-0071-1：参数化 active-set QP 求解及热启动。BIT 的 condensed 决策量约3H，稠密 Hessian 存储 O(H²)，常规稠密分解可达 O(H³)；总时间还依赖工作集变更和具体复用，不能保证实时截止期。
- [OSQP 官方作者论文页](https://web.stanford.edu/~boyd/papers/osqp.html)，Stellato 等，2020：基于 ADMM/operator splitting 的凸 QP 求解，可复用系数矩阵结构；精度、缩放、迭代停止与不可行诊断影响成本。TDT 调用 OSQP 并不自动获得任意问题上的全局非线性最优性。
- [Mellinger 与 Kumar，ICRA 2011](https://doi.org/10.1109/ICRA.2011.5980409) 是 minimum-snap 的相关经典文献。本轮核对书目信息，未完整取得出版社正文，因此不据其全文声称 TDT 与该文逐式等价。

上述论文为理论依据，未完成论文—代码逐式等价证明，也没有本轮 CPU 耗时对比或跨工程性能排名。

## 5. 对原 Sentry 的可用结论

可学习的是显式划分地图查询、几何路径、时间轨迹、跟踪反馈与诊断责任；不是引入完整上游系统。PB ws 的 dependencies.repos 混合固定 SHA 与 main/humble 等浮动分支，只有父仓库 SHA 不足以复现全部依赖。正式引用应固定每个依赖及资产版本。

后续在本轮已授权的纯离线算法比较范围内，应使用同一合成栅格、同一碰撞判定、同一时间和坐标约定，分别记录搜索成功率、路径长度、轨迹约束最大违例、失败码和 CPU 时间；独立验证端点、段间连续性、采样间碰撞遗漏与无解拒绝。几何路径质量与实际反馈跟踪误差必须分开报告。当前无武装理想四舵轮夹具的物理反馈只能评价其冻结工况，不能证明这些导航模块已经移植或整链可运行。

本轮没有修改原 Sentry 导航或控制生产代码，没有解除自主控制/强化学习的人工审核门禁。研究结论不能替代实装标定、物理停车、安全审核或学生独立答辩。
