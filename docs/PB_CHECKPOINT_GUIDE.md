# PB检查点操作入口
恢复使用交付包01_SOURCE中的Git bundle，clone后切换交付记录给出的SHA。04_EXPERIMENTS中的runs覆盖到恢复工作树。大型资产仍依赖manifests/V016_ASSET_MANIFEST.json和project_memory/RECOVERY_GUIDE.md列出的受控来源。
环境检查沿用 CHECK_ENVIRONMENT.sh 和 CHECK_PROJECT_STATE.sh。
Isaac连接沿用 tools/gui_link.py 与已安装isaac-sim-remote技能。连接前查询当前实例，人工现场恢复规则仍有效。
ROS构建沿用 source /opt/ros/jazzy/setup.bash 后 colcon build --base-paths ros2_ws/src，并指定独立build/install/log目录。
服务器组件实验入口为 bash runs/pb_checkpoint_20261206/run_actions.sh。使用独立domain189和已知全空闲教学costmap。
已有物理、数学和PB接口实验入口均保留在各阶段报告。历史索引位于 manifests/PB_HISTORY_INDEX.json，完整交付记录位于 manifests/PB_HISTORY_DELIVERIES.json。
导航服务器Action实验已完成，暂不扩展零散边界测试。当前任务见 project_memory/NEXT_ACTION.md。
