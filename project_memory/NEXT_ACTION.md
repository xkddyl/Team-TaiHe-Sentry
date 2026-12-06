# 导航专项研究后的恢复入口

当前已测代码 `a5e44dfa6cdeffa16665e6ba817ba745bcf32933`。报告 `reports/NAVIGATION_STUDY_20261206_REPORT.md`；回执 `runs/navigation_study_20261206/RESULT.json`；最终交付提交、源码bundle与证据归档见 `../DELIVERY_NAVIGATION_STUDY_20261206.json`。

主矩阵90组中75通过15失败；开放地图消融50组中40通过10失败。失败主要是固定MPC未处理0.4s观测延迟。没有改门限或调参掩盖失败，也不据五种子判普遍优越性。140组CSV状态转移复算通过，22项相关测试通过。

继续同一通用CPU实验，先冻结延迟补偿/状态预测对照，再实施研究。命令：`python3 tools/navigation_study.py --output runs/navigation_study/<new-run-id>`；消融加 `--protocol config/navigation_study_ablation.json`；复算用 `--verify-traces runs/navigation_study_20261206/experiment_02`。

运动学和PhysX夹具冻结；无新增失败证据不要重做。Isaac最后只读核对PID69426、原stage、timeline停止，root/session哈希前后相同；需要使用时先重新核对真实实例。感知、标定和历史SLAM指标继续暂停。真实机械、停车和安全门禁仍需人工；不接自主哨兵执行链。
