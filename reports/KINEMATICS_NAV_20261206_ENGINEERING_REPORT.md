# 无武装四舵轮运动学与通用导航实验报告（2026-12-06）

## 结论与开发基线

唯一仓库 Team-TaiHe-Sentry，工作树 `/home/xkddyl/RoboMaster/Taihe-sentry/sentry`，分支 `fix/v016-night-reliability-20261206`，起点 `80f2692200e3c824567d5ee378ca0fc1e90ae875`。本轮从既有纯数学 `tools/swerve_kinematics.py` 调用正逆运动学，没有修改该文件、原 ROS 包、真实机械几何、冻结资产或地图。最终提交、工作树、bundle 和证据归档 SHA 见仓库外 `../DELIVERY_KINEMATICS_NAV_20261206.json`（避免提交自指）。本地保存，没有推送、合并 main 或发布版本。

**原运动学无需重构。** 独立无武装夹具在修正地面接触表示后，完整三次连续重复、49 阶段、8704 条物理观测通过预冻结标准，状态为 `PASS_WITH_LIMITS`：仅覆盖此理想对称几何与低速平面工况。真实底盘轴向、实装外参、轮胎模型、负载变化、真实停车仍 `PENDING_HUMAN_REVIEW`。不是实车或自主哨兵验收。

通用 CPU 导航实验完成 A*、可见路径简化、五次最小 jerk 时间参数化、前馈 P 与有限时域 MPC 的六组实验；输入为已知合成静态地图和理想平面状态。结果 `PASS_WITH_LIMITS`，不构成真实感知导航验收。没有连接原哨兵控制链，也没有复制上游框架。

## 预先确定的模型和标准

协议在任何相应实验前分别提交 `546bfa9`（运动学）和 `8900c5e`（导航）。原始配置保留于每个运行的 PROTOCOL.json；后续没有降低门限。

四轮中心为 (±0.3, ±0.25)m，轮半径0.1m、宽0.05m；车体8kg，四轮各1kg，四转向载体各0.2kg。x前/y左/z上，转向轴Z、轮轴Y，SI与rad。CPU PhysX 120Hz；真实采样时刻取 SimulationManager 仿真时间，另存本机单调时间。目标只送关节驱动；没有在运动期间设置模型位姿。真实车体速度/位姿来自 Articulation，正运动学用实际关节位置与速度，不用目标速度冒充反馈。GT只评价，不参与原工程定位或地图。

独立对称布局解析基准：u_i=v_x−ωy_i，v_i=v_y+ωx_i；由实际角/轮速重建 u=r·dq·cos(q)、v=r·dq·sin(q)，再用平均和闭式转动项求车体速度，与生产最小二乘正解独立比较。数学闭合不等于轮地无滑动。

每工况4s，后2s统计稳态；一般先停车2s，方向反转不插入停车；三次连续重复没有重置位姿。平移RMS≤0.04m/s，偏航RMS≤0.05rad/s，倾斜≤5°；停车必须真实线速/角速各低于0.05、目标归零且连续≥0.5s，采样间隔≤0.1s。新误差预算为冻结的探索性工程标准，不冒充真实硬件指标。含驱动门控、过渡过程与全部失败记录。

## 实验发现、修复与因果边界

1. 初始夹具把 wheel 刚体与 wheel joint 写到同一个 USD prim，破坏刚体定义；`fixture_alias_red.*` 保存负例。改为 `/Lab/Joints/` 独立关节路径，专项验证每个关节连接两个独立刚体、世界锚点一致。初次运行 PID61938 崩溃，未形成有效运动回执。
2. 曾用 attach 已持有的旧 stage 恢复现场，替代 PID68546 再次出现 `NULL TfWeakPtr<SdfLayer>` 崩溃。改为保存 layer 字符串、释放旧对象、官方 open_stage_async 重开并恢复内存编辑。单实例退出后才启动替代；当前 PID69426。两次失败和恢复脚本均保留，未把崩溃当作成功。
3. `baseline_01` 完整运行但 FAIL：最大倾斜13.69085°，首轮纵向/斜向/旋转误差超限，三个停车阶段证据不足。独立数值闭合约3.05e-16m/s，故没有据此修改原运动学。
4. 相同夹具静止诊断：圆柱改凸包表示仍下沉（`convex_smoke_01`）；实测质心、惯量符合设置。`contact_smoke_01/contacts.jsonl` 3712条接触数据，部分箱体地面接触点落在约z=−0.05m而几何表面为z=0。改用官方平面碰撞体，保留可视箱体、同一z=0支承面/摩擦/轮径/质量/驱动后，`plane_smoke_01` 9320条接触记录最低接触位置约−1.04e-5m，静止最大倾斜约1.51e-5°。最终默认平面碰撞体，保留 `ground_collider="box"` 复现入口。此证据定位到夹具接触表示相关路径；未证明 NVIDIA 内部某个具体缺陷，不声称已修复引擎。
5. 分析器 NumPy bool_ 无法写标准 JSON，原始失败栈保留；显式转布尔，真实 PASS/FAIL 输出路径红绿回归，不用字符串代替布尔。
6. 实验收尾原有日志写失败会跳过 stop；现在独立捕获 I/O 异常仍停止、重开。提前拒绝匿名根层和脏子层，保留根层/session未保存编辑；全部11层逐层哈希验证。Kit 场景回调曾延后修改视角和空 physicsSettings；保存前后差异，恢复初始内容，并等待回调后再恢复/复核。重开失败仍明确记录 FAIL。

碰撞表示依据：[Omni Physics 官方碰撞文档](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/110.0/dev_guide/rigid_bodies_articulations/collision.html)，以及本机110.1.13 physicsUtils.add_ground_plane 实现；没有放宽资产或安全检查。

## 最终物理结果

`baseline_02/EXECUTION.json` 与 `analysis/RESULT.json`：49阶段均PASS，三次重复性均PASS；最大倾斜0.00112241°。下表为三次重复中最差稳态RMS，非平均掩盖失败。

|工况|目标(vx,vy,ω)|目标对PhysX平移RMS m/s|目标对PhysX偏航RMS rad/s|实际轮速FK对PhysX平移RMS m/s|
|---|---|---:|---:|---:|
|stationary|0,0,0|0.000909|0.000298|0.000992|
|longitudinal|0.2,0,0|0.000313|0.000360|0.000235|
|lateral|0,0.2,0|0.000259|0.000598|0.000211|
|diagonal|0.14,0.14,0|0.000359|0.000630|0.000307|
|rotation|0,0,0.3|0.001190|0.011446|0.007233|
|combined|0.15,0.08,0.2|0.003523|0.008629|0.014991|
|forward_before_reverse|0.2,0,0|0.000320|0.000363|0.000236|
|direction_reverse|-0.2,0,0|0.000230|0.000286|0.000261|

物理偏差不能都归于数学误差：复合运动存在轮地滑动/驱动过渡，实际轮速正解与车体反馈差异仍有量值。所有原始关节、目标、位姿、速度、时间保存在 samples.jsonl；分析输出 phase_summary.csv、repeatability.csv、summary.csv、tracking.png/pdf；显式误差曲线 errors.png/pdf（保留全部过渡过程）。关闭前另外采集1s真实反馈，然后停止timeline。原始baseline_01失败不会被覆盖。

## 导航研究与实验

固定版本、许可证、源码入口、论文、复杂度和接口见 `reports/UNARMED_NAV_RESEARCH_20261206.md`、`research/SOURCES.json`。PB是所核配置的Theta*与前视PID；TDT包含栅格/动力学搜索和多项式QP；BIT包含MINCO_S3NU和速度积分模型MPC。MINCO的线性规模表示计算不等于整个非线性避障优化无条件O(N)；BIT也不能因根许可证而整体复制。没有宣称上游在本轮已构建或运行。

本机独立实验在10×6m合成已知地图、两个静态矩形障碍、半径0.2m圆形机器人上进行；栅格0.1m，规划余量0.15m。参考峰速0.25m/s，采样0.05s；控制器使用理想位置，独立被控模型包含0.15s速度滞后与固定种子噪声。MPC预测使用积分器，预测窗10步，速度分量/加速度约束；不是车辆轮胎动力学模型。五次轨迹在折点停车，不是MINCO优化器，也没有把这条路线接到PhysX或哨兵执行器。

- 原 `navigation_01`：规划2.814835s超过冻结0.5s门限，FAIL保留。
- profile证实重复numpy分配和密集边采样为热点。连续线段到矩形的精确距离检查加无向边缓存，既修复窄角采样漏碰、障碍内零长度路径误放行，也减少重复工作。
- `navigation_02`：0.150713s；路径与六组状态逐值不变，Python峰值内存499344→931928 bytes，明确用内存换时间。
- 独立审计发现末次积分后没有写CSV，终端指标无法完整复算。负例注入末步扰动，复现CSV终端0m而指标10m；修复为保存 terminal observation，并标记 command_applied=0。所有状态指标从完整CSV计算。
- 最终 `navigation_03`：规划0.191943s，CPU0.193503s，峰值931928 bytes；展开1740/发现1886，路径10.520505m，参考78.903786s；每组1660行含82.95s终端状态。保持原tracemalloc计时口径，不通过移除测量开销获得通过。
- 三种子前馈P跟踪RMS 0.005252–0.005332m；MPC 0.000778–0.000781m。终端最大误差0.000477m；六组采样碰撞数0。MPC单步p95约0.881–1.036ms，P约6.86–13.25μs。图为 navigation.png/pdf。重复性按冻结标准通过。

规划线段连续碰撞检查通过；实际离散被控轨迹仍是每0.05s采样评价，不能声称连续时间绝对无碰撞。MPC未含障碍约束，参考安全余量并不保证任意扰动下安全。理想状态、圆形足迹、静态地图及单一工况结果不能替代真实感知、动态障碍和实车验收。

## 构建、专项验证与保护

未改ROS源码或依赖；沿用上一轮两个包构建、172 ROS与9 USD不同用例的合格回执，没有重新包装成新构建。新专项40个不同用例：系统环境38通过、2个USD环境跳过；现有Isaac Python执行夹具11通过（其中9与系统重复、2补齐）。最终0失败、无剩余未执行新用例。日志 `final_regression.*`、`final_usd_fixture.*`；早期失败均保留。17个冻结地图哈希全部一致，`frozen_maps.stdout`。没有新增系统安装、远端发布或第二主工程。

## 恢复入口、限制与下一步

在仓库根目录，先执行 `python3 tools/gui_link.py status` 核对认证实例与停止状态；不要假设旧PID仍有效。

```bash
# 在已有实例运行完整无武装实验，自动建立唯一证据目录；会临时切场景并恢复
python3 tools/gui_link.py run-file --allow-remote-exec --timeout 900 --file tools/run_unarmed_swerve_remote.py
# 将下面路径替换为上一步打印的output
python3 tools/analyze_unarmed_swerve.py runs/unarmed_swerve/<run-id>
# CPU通用导航，输出目录必须不存在
python3 tools/unarmed_navigation_experiment.py --output runs/unarmed_navigation/<new-run-id>
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider tests/test_unarmed_swerve_analysis.py tests/test_unarmed_navigation.py tests/test_unarmed_swerve_fixture.py
```

运动学主实现冻结，不做无依据重构。后续可在同一通用实验中预先确定不同负载、摩擦、速度与角速度范围，并比较导航失配/扰动/无解拒绝；不能把本次低速结论扩展到全工况。箱体地面接触的引擎内根因仍NOT_TESTED；当前平面夹具可复现并通过。最终 PID69426、timeline停止、无非零速度目标；FINAL_SESSION_RECHECK.json 证实全部11层与本轮首次入口快照一致。原先提前校验留下的差异回执 FINAL_SESSION.json 保留。

雷视融合、相机吞吐、雷达算法、实机标定、历史SLAM性能整改按用户要求暂停，保留代码、历史失败指标和队友接口。机械轴向、实装标定、物理停车、实机安全审批、学生独立答辩继续人工审核。没有自主机动/攻击/瞄准/发射开发，也没有解除仓库门禁。
