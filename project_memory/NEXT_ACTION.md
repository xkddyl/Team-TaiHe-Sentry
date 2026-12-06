当前阶段 V016_ACCELERATION_DYNAMICS_REVIEW。任务状态唯一入口 TASK_QUEUE.json。

新增独立 PhysX 平移、摩擦、接触、转动与自由落体重复实验已运行。60 Hz 转动误差超出冻结门限，保留 FAIL。原 RMUL 场景、dirty layer 内容及 timeline 保持一致。此前 GUI 未连接和切场 BLOCKED 为历史状态，已由鉴权连接与独立内存 Stage 方案解除。

证据 runs/dynamics_03（首次失败）、runs/dynamics_04（显式力模式）、reports/ACCELERATION_REVIEW.md。成果入口 bash scripts/SHOW_CURRENT_RESULTS.sh。

PB 控制器 NOT_TESTED，BIT 未启动。实际机械坐标、传感器标定、生产恢复发布链及实机安全继续待专项验收。

D01—R01已逐项执行，TASK_QUEUE无PENDING/RUNNING。D05保留FAIL，其余限定结果按清单进入技术评审。最终统一交付使用../deliveries/LATEST，压缩包路径、大小、SHA256及恢复位置见../deliveries/LATEST_RECEIPT.json。
