# 旋转坐标系中的加速度与物理反馈采样

设惯性系位置 p=c+Rr，c 为动系原点，R 为平面旋转矩阵，J 将向量逆时针转 90°。角速度 ω=dθ/dt，角加速度 α=dω/dt。利用 R'=ωRJ 两次求导：

v=c'+R(r'+ωJr)

a=c''+R(r''+2ωJr'+αJr−ω²r)

各项均以米、秒、弧度为单位。假设时钟均匀、姿态可微、点的位置至少二次可微。样例取 c=0、r=(t,0) 米、θ=t 弧度，旋转坐标中的径向速度恒定，惯性系仍同时出现向心及科里奥利项。质量、力矩及轮地接触没有进入这组运动学方程。中心差分使用左右相邻点，舍去端点。在此光滑样例上频率每加倍，最大矢量加速度误差约降至四分之一，从 10 Hz 的 0.003689 到 80 Hz 的 0.00005816 m/s²。有限差分对测量噪声的放大随步长缩短而增加，本试验只检验无噪声样本。

复现：MPLBACKEND=Agg python3 tools/acceleration_sampling.py /tmp/accel-new-directory

历史 physical_01 的两段各 2979 行，按各自行时间差积分，间隔 16.67 至 66.67 ms。左右矩形和梯形积分的终点残差分别为 17.200、17.207 和 17.204 mm。更换三种积分公式只带来微米级变化。子步内取样时刻、同点速度以及相对切向滑速缺乏配对观测，残差来源仍未确定。两段统计值相同，不能当作独立工况。

现场已用鉴权客户端核实 root layer 和匿名 layer 均为 dirty，缺少这些未保存修改的可恢复副本。独立 PhysX 实验 BLOCKED。ROS Bridge 最新扩展回执为关闭。整车静态截图、下位机版本和许可证附表见 runs/skill_usage_20261207/RESULT.md。下位机目录版本按原回执保留，所有文件清单含编译产物，只有 Keil FilePath 是工程编译输入声明。

本次使用现有 remote Skill 的鉴权查询方式。恢复及发布专项回归在 e4e87d1 的对应模块上执行，8 项通过。进程被强制中断后的恢复、生产数据及硬件验收仍待验证。历史 12 项大型私有备份未重读。PB 控制器 NOT_TESTED，BIT 未启动。


## 续跑实测与勘误

2026-12-07 续跑采用本机 PhysX 自带测试使用的 StageCache attach_stage / simulate / fetch_results 接口。GUI 保持原 RMUL Stage，隔离的内存 Stage 只有 0.1 m 立方体和重力场。先保存独立协议，再执行 1/2 kg × 60/120 Hz 四组各 0.5 秒实验。新增 180 条 PhysX 反馈。没有在步进过程中设置位置或速度，没有启动 GUI timeline。每组结束 detach，最终 PhysX is_running=False。

先前“必须切换 GUI 场景才能做物理实验”的实现选择已经解除。此前 BLOCKED 记录保留为历史情况。本次 root/session dirty 层导出到 runs/accel_review_02/private_layers，仅本地保管。执行前后所有已使用层 ExportToString 的 SHA256 一致，原场景对象一致。

60 Hz 位置最大误差 0.04087525 m，120 Hz 为 0.02043735 m，质量变化下观测一致。速度误差小于 0.0000022 m/s。位置偏差与半隐式欧拉自由落体累计项 g·t·dt/2 一致，这是本自由落体样例的数值特征，不能用于断定历史轮式接触实验残差的根因。实验不含接触、摩擦、转动和外加力矩，这些仍为 NOT_TESTED。四组均满足事先固定的位置 0.05 m、速度 0.02 m/s 门限。每组只有一次运行，未声称独立重复性通过。

实际修复差分函数接受空分量数组、广播步长及极小步长导致非有限输出的问题。整改前 before.log 保存反例，整改后 8 个专项测试通过。该变更只影响独立数学评价工具。数学推导检查使用 mathematical-verification Skill，物理 API 依据本机固定版本 PhysxSimulationInterface.py 测试源码。

原始数据、协议、执行代码、保护回执和曲线位于 runs/accel_review_02。物理复算入口为 python3 tools/analyze_passive_physics.py runs/accel_review_02。
