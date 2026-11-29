# V015.4/V016 人工复核记录

审核状态：`PENDING_HUMAN_REVIEW`

<!-- required-reviews: COORDINATE_CONTRACT, SLAM_TIME_MODEL, TF_GROUND_TRUTH, ICP_DEGENERACY, OCCUPANCY_MODEL, CONTROL_SAFETY, MAP_TRANSACTION, RESEARCH_DESIGN -->

本文件是发布门禁的机器可读审批记录，不是 AI 可代填的验收表。只有
`config/human_review_authority.json` 中明确授权的人工复核人才能填写。
每行必须记录其实际复核的完整 40 位提交 SHA、带时区的 UTC 时间和一个真实
证据文件及其 SHA-256。

发布前必须：

1. 将第一行状态改为 `APPROVED`。
2. 为全部 8 个审核 ID 各填写且只填写一行。
3. 结论填写精确值 `APPROVED`；`REJECTED`、`PENDING` 或空白均阻断。
4. 复核日期不得早于门禁最大有效期，也不得位于未来。
5. 审核提交必须与发布门禁指定的 reviewed commit 一致。
6. 证据必须位于项目内，文件存在且 SHA-256 一致。

| 审核ID | 审核项 | 复核人ID | 日期(UTC) | 结论 | 审核提交 | 证据 | 证据SHA256 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| COORDINATE_CONTRACT | 坐标变换与机械轴 |  |  |  |  |  |  |
| SLAM_TIME_MODEL | SLAM时间与状态估计 |  |  |  |  |  |  |
| TF_GROUND_TRUTH | TF与Ground Truth时间语义 |  |  |  |  |  |  |
| ICP_DEGENERACY | ICP几何退化 |  |  |  |  |  |  |
| OCCUPANCY_MODEL | 概率占据地图模型 |  |  |  |  |  |  |
| CONTROL_SAFETY | 控制与停车安全 |  |  |  |  |  |  |
| MAP_TRANSACTION | 地图事务与文件系统 |  |  |  |  |  |  |
| RESEARCH_DESIGN | 科研实验设计 |  |  |  |  |  |  |

## 人工复核范围

- 坐标：核对机械模型、TF、传感器原点、雷达测量原点和历史关键帧证据。
- 时间：区分采集、发布、接收、处理和仿真 epoch；确认不外推、不猜测。
- Ground Truth：确认只用于独立评价，不进入估计器和回环。
- ICP：确认小 RMSE 不代替全局位姿正确性，重复结构得到独立反例覆盖。
- 占据地图：确认未知保留、高度带交集及真实观测语义。
- 控制安全：确认 NaN、超时、通信失败、稀疏/倒序停车证据均 fail closed。
- 地图事务：确认完整文件集合、原子交换和失败恢复。
- 科研：确认冻结门限、独立真值、失败回执及历史指标未被改写。

## 责任边界

AI 开发代理不得填写复核人、日期、证据或结论。学生独立答辩、机械核对、
负责人签署和现场安全审批均保持 `PENDING_HUMAN_REVIEW`。
