# 人工验收操作索引

当前规范包为 ../Team-TaiHe-Sentry_PB_Checkpoint_20261206_c293d7a.tar.gz。
SHA256为773e1bac4af5aaae8ea4ab8f891fee52bbb7157b63fdd321f8f1ab54119e2f98。
恢复命令在包根README.md，版本在01_SOURCE/REVISION.json。恢复后执行sha256sum -c SHA256SUMS并确认Git HEAD。已完成的恢复回执见 ../DELIVERY_PB_CHECKPOINT.json。

|操作|已有入口|
|---|---|
|环境及工程状态|CHECK_ENVIRONMENT.sh、CHECK_PROJECT_STATE.sh|
|受控原始资产恢复|project_memory/RECOVERY_GUIDE.md、manifests/V016_ASSET_MANIFEST.json|
|Isaac现有实例连接|tools/gui_link.py及本机isaac-sim-remote技能，先核对实例身份及现场|
|ROS源码构建|docs/PB_CHECKPOINT_GUIDE.md中的独立colcon目录命令|
|地图服务与QoS复现|runs/pb_map_transport/README.md、run.sh|
|标准插件契约|runs/nav_contract_01/README.md|
|规划和平滑Action及生命周期|runs/pb_checkpoint_20261206/run_actions.sh|
|运动学与PhysX历史结果|manifests/PB_HISTORY_DELIVERIES.json|
|物理轨迹离线复算|reports/PHYSX_PATH_20261206_REPORT.md|
|连续轨迹及轮里程计对照|reports/CHASSIS_CONTINUOUS_20261206_REPORT.md|
|历史失败、版本和恢复索引|manifests/PB_HISTORY_INDEX.json、PB_HISTORY_DELIVERIES.json|
|学生答辩和人工签核|docs/PB_STUDENT_REVIEW.md、manifests/PB_FINAL_ACCEPTANCE_MATRIX.json|

本轮索引供成员按评审范围独立复现，当前冻结阶段不自动重跑实验。

## 外部依赖及许可
恢复包需要单独安装Ubuntu环境、ROS 2 Jazzy及本机Nav2 1.3.13。Isaac 6.0.1、GPU驱动、认证连接技能属于外部运行环境。原机器人CAD、场地和USD嵌套资产按受控资产清单恢复，缺失时保留BLOCKED，不以源码bundle代替完整资产恢复。

PB父仓库与控制器的Apache-2.0记录见manifests/PB_CHECKPOINT_REFERENCES.json。再分发应保留许可证和版权声明，并逐项检查子模块。BIT仅保留参考，其部分依赖另有LGPL/GPL/MIT许可；TDT根MIT不覆盖所有依赖。未知许可内容须先审核。完整Git历史仍需历史资产授权审查，当前包为本地受控恢复用途。私有资产授权不能由开源代码许可证推导。

未识别历史版本字段、旧overlay和未知目录原位保留。已有包及历史报告保留，本轮评审材料另存补充检查点。
