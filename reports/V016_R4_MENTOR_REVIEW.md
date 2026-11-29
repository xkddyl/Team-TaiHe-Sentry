# V016-R4 导师复核清单

## 必须独立复核

1. 坐标：核对机械模型中局部轴、base 原点、云台链和候选
   `R_slam_from_base`。未签字前不得应用候选旋转。
2. 时间：核对 LiDAR 测量时刻、里程计插值、IMU 偏置和 Ground Truth
   是否真正独立。
3. 停车：抽查倒序、重复、NaN/Inf、99 秒间隔和缺失证据反例，确认
   `evaluate_stop_evidence()` 是实际 `confirm_motion_stop.py` 使用的函数。
4. 审批：确认 `create_github_release.sh` 在远端状态变更前调用门禁；
   尝试空文件、表头、REJECTED、未知审核人、过期和提交错配。
5. 地图：复核 staging 不复制旧代际，原子 exchange 前后目标目录仅包含
   完整旧集合或完整新集合。
6. 资产：在临时根执行合成恢复故障注入；确认真实远程恢复仍未重跑。
7. 依赖：检查 CI 是否安装 `requirements.lock`，ROS 容器是否重建两个包并
   运行节点级测试。
8. 许可证：BIT 根 Apache-2.0 不能覆盖 IKFoM GPL-2.0、ROS interfaces
   GPL-3.0、qpOASES LGPL-2.1 或仍为 TODO 的模块。

## 开发方没有关闭的事项

- R4-01：`BLOCKED_PENDING_HUMAN_REVIEW`
- R4-06 本地资产布局：`BLOCKED_ASSET_MANIFEST_INVALID`
- R4-07：`PENDING_HUMAN_REVIEW`
- R4-13：多个第三方模块许可证 `NOT_VERIFIED`
- N33/N34/N36/N37/N38：原始导师报告不在本地，`NOT_VERIFIED`
- 物理停车、Isaac 完整通信、硬件标定、跨设备恢复、学生答辩：
  `NOT_TESTED` 或 `PENDING_HUMAN_REVIEW`

## 建议审计顺序

先审计生产调用链和反例测试，再审计报告；不得以 87 项测试总数为统一 PASS。
发布门禁当前应保持阻断，任何签名必须由真实负责人完成。
