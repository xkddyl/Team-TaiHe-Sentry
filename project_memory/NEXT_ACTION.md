阶段收尾后进入成果展示与独立技术评审，不扩展算法、不启动BIT。

当前版本以 `git rev-parse HEAD` 为准。运行 `bash scripts/SHOW_CURRENT_RESULTS.sh` 查看历史回放和整改矩阵。Isaac静态入口见 `python3 -m tools.preview_static_model --help`；当前GUI未连接，实时预览NOT_TESTED。

N39完整采集链、生产数据消费者、旧恢复发布全链及硬件事项继续保留未关闭，不以本轮离线检查替代系统验收。12项USD补测通过；247项历史通过不重复计数。

V016_ACCELERATION_DYNAMICS_REVIEW：2026-12-07 实际鉴权查询 PID 123960，RMUL 场景停止，root 和匿名层含未保存修改。独立 PhysX 切场实验 BLOCKED。新增数学研究及测量复算见 reports/ACCELERATION_REVIEW.md。下一入口为 bash scripts/SHOW_CURRENT_RESULTS.sh。

续跑已完成隔离内存 Stage 的 PhysX 自由落体，180 条原始记录，现场哈希保护通过。见 runs/accel_review_02。摩擦/转动、强制中断恢复和浏览器实视检查仍待完成。
