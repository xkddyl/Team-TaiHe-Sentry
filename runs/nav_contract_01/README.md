# 标准组件契约实验
起始提交18009307aed78468bbc7198ce0f6f5d7f90c94a5。安装Nav2 1.3.13。source保存同版本源码及PB固定控制器b542c5794b91fba2bb3fe2cbdc72fcf854fedb1a的Apache-2.0源码，保留许可证头。构建对象是教学调用器，链接现有Nav2库。

ThetaStar重复终点源于theta_star.cpp backtrace：第一次push目标后path_rev.size()==1，不推进父节点；第二轮再次push目标才推进。反转后成为重复终点。输出使用栅格中心世界坐标，原始算法不提供连续输入终点精度保证。generatePath失败分支清空raw_path并返回false，取消分支抛PlannerCancelled；本轮这些分支仅完成源码阅读。原始backtrace追加输出，调用者应使用空容器。

SimpleSmoother已通过公共smooth()实际调用。教学CostmapSubscriber通过公开callback注入明确的40×40全空闲地图，绕开DDS仅用于本地算法契约。
12点折线路径被平滑，点数、frame及端点位置保留，姿态允许重算。前后y数据见public_12.log。负预算抛SmootherTimedOut。
1点/2点路径返回true且保持位置，即使负预算也不进入优化循环。
空路径raw调用退出139，源于方向分段代码size()-1无符号下溢并访问空poses。public_0.log及exits.txt保留失败。教学入口增加空路径检查，empty_guard.log确认正常拒绝；--raw保留直接调用复现。系统Nav2库未改动，不能据此声称其空输入缺陷已修复。Nav2服务器入口自己的输入检查未在本轮验证。
最大迭代次数分支在smoothImpl恢复last_path后直接return，public smooth最终true；因此true不能普遍解释为达到优化容差。这里只完成源码核查。

PB接口审计：
输入为全局Path、机器人Pose、TF与局部costmap。transformGlobalPlan处理最近路径段并裁剪历史点，空全局路径、TF失败、空局部路径均有异常。
距离/角度PID采用固定dt，积分与输出限幅。i_out在积分状态截断前计算。曲率及接近终点缩放影响平移速度，旋转受enable_rotation配置控制。
输出TwistStamped为平面x/y及偏航速度，路径碰撞检测抛PlannerException。setSpeedLimit仅告警，未实现限制。部分transformPose调用未检查返回值，应保持待复现事项。
数学模型是全向平面速度跟踪，未表达四舵轮驱动动力学。依赖nav2_core、nav2_costmap_2d、nav2_util、pluginlib、TF和ROS消息。固定PB子模块尚未构建/加载/运行，Jazzy接口适配结论保持NOT_TESTED。
PB整体待验收。物理参考点和同步研究仍登记，BIT/TDT工程没有启动。

复现命令，在仓库根目录：

    source /opt/ros/jazzy/setup.bash
    cmake -S runs/nav_contract_01 -B /tmp/nav-contract-build
    cmake --build /tmp/nav-contract-build
    /tmp/nav-contract-build/smooth_lesson 12
    /tmp/nav-contract-build/smooth_lesson 0

原始空输入崩溃在隔离进程复现：

    timeout 10 /tmp/nav-contract-build/smooth_lesson 0 --raw

本轮没有有限值/NaN、带障碍平滑或服务器action链验收。已有日志仅覆盖列出的本地直接调用工况。
