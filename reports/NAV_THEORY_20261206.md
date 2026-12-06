# 导航理论专项：导数代价、控制边界与失败语义

日期：2026-12-06。状态：固定源码静态核查与论文选节阅读，**未复现参考算法、未构建参考工程、未对上游求解器做故障注入**。本报告补充此前调研，聚焦算法名称不能表达的数学条件和返回语义。固定来源见 `runs/navigation_study_20261206/research/SOURCES.json`。

## 本次新增事实

- TDT MinimumSnap 默认 order=6 是六个系数（五次多项式），_maxdx=3，所以默认导数代价是 jerk；还存在一次项系数正则，不能称为纯 minimum jerk。
- BIT 优化器达到 L-BFGS 最大迭代数时仍可生成候选；产生轨迹不等于收敛。非有限代价时 planner 可能继续经已有检查认为安全且未过期的旧轨迹。
- BIT 每次求解新建 qpOASES QProblem 并调用 init；没有在该路径使用 hotstart。保留上次控制量不等于求解器热启动。
- TDT 接受 SolvedInaccurate 后另做有限值及残差检查；PB 将部分错误抛给 Nav2，不验证物理停车。

## 1. Minimum Jerk、Minimum Snap 与 MINCO

以下为独立数学推导。固定 T>0，位置 p(t)，定义 J_s=∫₀ᵀ||p^(s)(t)||²dt。jerk 是 s=3，snap 是 s=4。位置单位为米、时间为秒时，代价量纲为 m²·s^(1−2s)，两者数值不能直接比较。

固定两端 p 到 p^(s−1)，对允许扰动分部积分 s 次得到 δJ_s=2(−1)^s∫p^(2s)δp dt，边界项为零。因此内部必要条件 p^(2s)=0，候选为至多 2s−1 次多项式。最优性还依赖平方积分凸性以及边界条件排除零代价自由度。自由时间、路径不等式或不同中间导数条件不能直接套用同一结论。

一维静止到静止 minimum jerk 满足两端位置及零速度、零加速度。令 τ=t/T，由六个边界方程得到：

    p(t)=p0+(p1−p0)(10τ³−15τ⁴+6τ⁵)
    J3=720(p1−p0)²/T⁵

每个中间点强制停下再拼接此五次插值，不等于联合选择中间速度/加速度的整体最优轨迹，也不等于 MINCO。

对 p=Σ c_k t^k，i,j≥s 时：

    Q_ij=[i!/(i−s)!][j!/(j−s)!] T^(i+j−2s+1)/(i+j−2s+1)
    J_s=cᵀQc

其余元素为零。若求解器采用 ½cᵀHc，则 H=2Q；只有整体正比例缩放整个目标才不改变极小点。令 b_k=c_kT^k，归一化时间后导数积分因子为 T^(1−2s)。缩短相同位移的时间，会显著放大导数代价。

MINCO 是一类满足特定条件的最小控制努力轨迹表示及参数映射，不是 snap 的同义词。论文建立固定条件下的唯一解、带状求解及梯度传播；其外层受限问题仍有局部极小、表示限制和有限惩罚/积分精度造成的约束残差。[MINCO 论文 IV、VII-B](https://arxiv.org/html/2103.00190)

### 固定源码对应

[TDT b85e90df6dda5dba9345fde92122e0e5337b8b24](https://github.com/T-DT-Algorithm-2026/tdt-nav-kit/tree/b85e90df6dda5dba9345fde92122e0e5337b8b24)：`src/MinimumSnapOsqp/minimumSnap.hpp` 默认 order=6、_maxdx=3。`minimumSnap.cpp::generateQ` 使用 min(_maxdx,order−1)；归一化路径包含 T^(1−2s)，另加 sub_Q(1,1)+=0.01/T²，非归一化加0.01。这是一次项系数惩罚，不能仅凭注释当成路径长度积分。generateA 还定义连续性及端点约束，必须同时读取。源码使用上三角矩阵表示，不能脱离求解器契约将缺下三角判错。

[BIT 8288b7520ecb635bb27f16b0d49e3cf304f37a72](https://github.com/Walker152/navi_minco_bit/tree/8288b7520ecb635bb27f16b0d49e3cf304f37a72)：`src/navigation/minco_planner/include/traj_opt/minco_optimizer.hpp` 实例化 MINCO_S3NU；minco.h 明确 s=3、非均匀时间及 headPVA/tailPVA。另有 S4 类不证明默认优化 snap。`src/traj_opt/minco_optimizer.cpp` 外层包含位置、速度、加速度等惩罚和时间映射，其总代价不应冒称纯 jerk 能量。

## 2. PID、前馈和 MPC 的理论边界

以下一般关系不构成对参考实现的稳定性证明。离散 PID 通常为 u_k=Kp e_k+KiΣe_jΔt+Kd(e_k−e_(k−1))/Δt。积分可以补偿特定稳态偏差，饱和时需处理 windup；差分项对周期和噪声敏感。前馈使用参考导数或模型预估输入，不能独自消除模型误差。

对理想积分器 p_dot=u，选择 u=r_dot+K(r−p) 后误差 e=r−p 满足 e_dot=−Ke。这个推导没有执行器滞后、延迟、饱和和接触；加入这些因素后不能继续沿用同一保证。

[PB 控制器 b542c5794b91fba2bb3fe2cbdc72fcf854fedb1a](https://github.com/SMBU-PolarBear-Robotics-Team/pb_omni_pid_pursuit_controller/tree/b542c5794b91fba2bb3fe2cbdc72fcf854fedb1a) 为 nav 父仓库 8b23e297279a1eebba2f7a72659f2cd9e25c8c22 的 gitlink。`src/pid.cpp::PID::calculate` 使用固定 dt_、误差积分/差分、积分状态限幅和输出限幅。i_out 在积分状态截断之前计算，不能描述为当前步积分输出总是先限幅；本轮未复现实例来判断其运行影响。`src/omni_pid_pursuit_controller.cpp::computeVelocityCommands` 将前视点距离和航向误差传入 PID，再作曲率/近目标限速。这不证明存在时间轨迹导数前馈。

MPC 每周期优化未来序列、执行第一项再滚动重算。BIT `mpc_solver.cpp::buildStepModel` 为全局平面积分器 A=I、B=ΔtI，状态 [x,y,yaw]，控制 [vx,vy,omega]。有限时域二次代价和线性界可形成 QP，但不自动带来闭环稳定、递归可行、硬实时或真实舵轮动力学保证。controller 还存在模式相关输出处理，求解器 yaw 解不能不检查调用路径就当成最终 yaw 输出。

## 3. 失败返回链：必须保留的区分

|模块/函数|可见拒绝或降级|不能据此宣称|
|---|---|---|
|PB transformGlobalPlan|空路径、坐标变换失败、变换后空路径抛 PlannerException|已给出有效控制或完成物理停车|
|PB computeVelocityCommands|路径碰撞检测失败抛异常|整条 Nav2 执行链必然安全停车|
|TDT MinimumSnap::solve|NoInputPath、InvalidControlPoint、InvalidTimeAllocation、BackendMismatch 等|所有失败都属于求解器不收敛|
|TDT osqpExecute|SolverInitFailed、NotConverged、NonFiniteSolution、InfeasibleSolution|有系数矩阵即成功|
|TDT iterate|无效采样曲线、碰撞仍在、迭代/时间预算耗尽|内部 solver 成功即整体成功|
|BIT MincoOptimizer::optimize|设置失败或部分 L-BFGS 失败返回 INFINITY；最大迭代数仍解码候选|产生轨迹等于收敛|
|BIT planner 优化调用段|非有限 final_cost 时可保留经安全/时效检查的旧轨迹|本轮新规划成功|
|BIT MpcSolver::solve|H≤0、参考不足、QP构建失败或init非成功返回false|已获得可接受新解|
|BIT controller|NO_REFERENCE/SOLVER_UNAVAILABLE/QP_FAILED 返回零目标并标记失败|真实速度已归零|

TDT osqpExecute 设置绝对/相对容差1e−8、最多20000次迭代、每轴时间限制0.1s。接受 Solved/SolvedInaccurate 后检查 allFinite()，以及缩放后约束矩阵最大违例≤1e−5。这不是以米表示的全连续路径误差。外层 iterate 在一次 solve/采样/碰撞处理结束后才检查耗时，不是对所有子过程的抢占式总截止时间。failure 在 success=false 时解释，不能为空原因就当成功。

BIT `src/navigation/minco_controller/src/mpc_solver.cpp:286–309` 新建 QProblem、setToMPC、init，区分最大工作集重算和不可行后返回 false；getPrimalSolution 返回值没有在本函数另行检查。这里只记录可见契约，没有注入求解器异常，不断言其必然产生无效解。`minco_mpc_controller.cpp:765–770,829–844` 明确返回零命令失败。

BIT `src/navigation/minco_planner/src/traj_opt/minco_optimizer.cpp:92` 接受 ret≥0 或 LBFGSERR_MAXIMUMITERATION；`src/minco_core/minco_planner.cpp:1160–1196` 非有限 final_cost 时检查旧轨迹 isTrajSafe 和过期状态，可能返回成功继续旧结果。需要记录轨迹身份与新旧来源才能解释这种成功。

OSQP 论文将最优性停止绑定原始/对偶残差，并分别定义不可行证据；达到次数或超时本身不是不可行证明。[OSQP §3.3–3.4](https://web.stanford.edu/~boyd/papers/pdf/osqp.pdf)

## 4. 复杂度须绑定结构和对象生命周期

M段、每段d+1系数的直接系数QP每轴变量n=M(d+1)。通用稠密存储O(n²)、稠密分解O(n³)，不是带状或稀疏求解的普遍下界。TDT先构造denseQ/denseA再转sparse，最终使用稀疏类型不能证明整个过程线性内存。

固定带宽的带状系统可作线性规模运算，不等于MINCO外层非线性优化总耗时为线性。后者还有约束采样数、迭代、线搜索和地图查询。自由时长与非线性约束也使固定时间凸QP的最优性不能直接外推。

BIT condensed QP变量约3H，显式稠密H存储O(H²)。总耗时还取决于工作集变化、退化、容差和线性代数。nWSR是工作集重算预算，不是毫秒截止期。每次新建对象意味着不能引用热启动性能收益作为本实现既成事实。

qpOASES论文区分warm-start（已有解）与hot-start（复用内部矩阵分解），并展示同一对象init后hotstart的用法。BIT last_u_global_用于控制变化约束，不等于这一内部复用。[qpOASES §1、§4.2–4.4](https://publications.syscop.de/Ferreau2014.pdf)

## 5. 实际阅读范围与限制

|论文|本轮实读正文范围|没有完成|
|---|---|---|
|MINCO，arXiv2103.00190v4，2022-04-14|IV-B定理及jerk例子；IV-C系数/带状系统；IV-D梯度相关段；VII-B限制|未逐页通读、未核完附录证明、未复现实验|
|OSQP，2020，36页PDF|§1.1问题定义、§3.3–3.4收敛/不可行/终止、§4 polishing开头|未核全部数值实验或代码等价性|
|qpOASES，2014，37页PDF|warm/hot start定义、§4.2–4.5接口和选项相关段|未核全部证明、版本差异或基准|

取得全文不表示通读全文。独立推导仅在所列假设下成立；没有将飞行器论文结果转为地面车验收。

许可逐文件判断：PB控制器Apache-2.0；TDT根MIT、依赖另算；BIT根Apache-2.0不能覆盖minco.h中SUPER LGPL-3.0-or-later/MIT、qpOASES LGPL-2.1、ros_interfaces GPL3。没有复制这些实现。

有价值的下一步纯离线验证对象是：解析导数积分与时间归一化一致性、缩放前后约束残差、无效时长拒绝、超时和不可行分离、旧轨迹回退身份/时效。这里只列验证对象，不声称已执行；不修改生产代码、不连接Isaac或原工程执行器。

## 6. 与本轮独立教学基准的解析对照

主代理实施的 `tools/navigation_study.py` 是独立CPU教学实验，不是上述参考仓库的复现。本研究代理未运行或验收其90组试验，不能预先给出成功结论。

固定L=1m、T=2s时，五次 h5=10τ³−15τ⁴+6τ⁵ 与七次 h7=35τ⁴−84τ⁵+70τ⁶−20τ⁷ 的约束集合不同：前者固定端点位置及v/a为零，后者还固定端点jerk为零。h5的端点jerk为60L/T³，在本例为7.5m/s³，故不属于后者的可行集合。

本轮使用Python标准库Fraction对多项式导数逐项乘积作精确有理积分，所得解析数值如下，未调用上游优化器：

|曲线|Jerk积分，m²/s⁵|Snap积分，m²/s⁷|对应约束|
|---|---:|---:|---|
|五次|720/2⁵=22.5|43200/2⁷=337.5|位置端点，v/a=0|
|七次|1120/2⁵=35|100800/2⁷=787.5|位置端点，v/a/jerk=0|

七次的snap积分在本例反而更大，并不推翻minimum snap性质，因为五次不满足相同jerk端点条件。这也不能证明五次“更优”：约束集、代价和用途必须先相同才能比较。MINCO并非仅将这些固定端点形函数逐段拼接；其参数化和中间条件处理另有结构。

解析核对的可复算方法：对系数c_k求d阶导数得到a_i，对所有i,j求和 a_i a_j/(i+j+1)，最后除以T^(2d−1)并乘L²；分别取d=3、4。所得值为数学积分，不是物理反馈测量或约束满足的运行证据。


## 7. 本机几何搜索的数学契约

当前教学基准 `tools/unarmed_navigation_experiment.py::astar` 的顶点是分辨率0.1m的整数栅格；八邻域边代价为1或√2，h是到目标的欧氏栅格距离。g和h都用“格长”计价，最终输出再乘分辨率，不能把搜索内部g直接标成米。

由三角不等式，h(n)≤c(n,n′)+h(n′)，且没有障碍时欧氏直线距离不大于任何折线路径长度。因此在当前非负八邻域图上h一致且可采纳；删除碰撞边不会使这个下界失效。代码只在更小g时更新，忽略堆中的旧g记录，在取出目标时结束。对该有限可达图及当前精确边判定，这支持A*搜索部分的最短图路径性质，不是连续空间最短路径保证。

clear_segment把机器人圆形足迹与规划余量合并，对整段到矩形的欧氏距离判断；对角线也必须检查，不能仅用两个端点空闲推断可通行。随后可见性简化采用“沿已找到路径选择最远可见点”的贪心规则，允许离开原栅格边；它没有求连续空间全局最优。这与在搜索中重连父节点的Theta*不同，不能把本实验称为PB配置的Theta*复现。[Theta*论文](https://arxiv.org/abs/1401.3843)

几何路径p(s)不决定到达时间。给定时间律s(t)后，速度为p_s·s_dot，加速度为p_ss·s_dot²+p_s·s_ddot。当前基准用逐段固定形函数给时间，折点停车并保证位置/速度/加速度连接；通常不保证jerk连续，更没有联合优化中间导数或时间。仅检查几何无碰撞不会证明加速度、延迟和控制约束可满足。

TDT的动力学搜索把速度加入状态并沿控制输入积分扩展，状态空间与代价不同；不能把二维A*节点展开数与它直接当同一问题的效率排名。本轮没有执行它或证明其具体启发式可采纳。理论复杂度、规划耗时和模型跟踪误差分别记录，不能互相替代。
