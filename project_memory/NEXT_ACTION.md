# 本轮后的恢复入口

已测代码 `3681ef77d0a7137da3cf02263a85bb5b7e27342c`；报告 `reports/KINEMATICS_NAV_20261206_ENGINEERING_REPORT.md`；回执 `runs/kinematics_nav_20261206/RESULT.json`。最终交付提交及本地bundle见 `../DELIVERY_KINEMATICS_NAV_20261206.json`。

四舵轮PhysX低速合成夹具三次重复通过；原运动学不改。通用导航六组理想状态实验通过，非感知导航验收。不要重跑历史整改或转回感知性能优化。新增40个不同用例通过；沿用已有172 ROS +9 USD、两包构建。17冻结地图不变。

最后PID69426，timeline停止，原场景11层内容与本轮入口一致；先 `python3 tools/gui_link.py status` 复核，不能假定旧PID仍有效。已有两个失败实例均结束后才启动替代；失败日志保留。

复现：已有认证实例可执行 `python3 tools/gui_link.py run-file --allow-remote-exec --timeout 900 --file tools/run_unarmed_swerve_remote.py`；独立CPU导航入口 `python3 tools/unarmed_navigation_experiment.py --output runs/unarmed_navigation/<new-run-id>`。原始数据、曲线、失败与专项命令均在本轮runs。

后续继续同一通用夹具/算法研究，先冻结失配、约束和无解测试标准，再实施；没有新增主框架。机械轴向、实装标定、物理停车、实机安全审批、学生答辩仍需人工。感知/相机/真实标定/历史SLAM性能按用户要求暂停。
