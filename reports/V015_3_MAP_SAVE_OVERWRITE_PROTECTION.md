# V015.3 正式地图覆盖保护

状态：`V015_3_FORMAL_MAP_OVERWRITE_PROTECTION_PASS`

停止审计发现并复现一个缺陷：全场地 Mapping 之后启动 Fusion，停止 Fusion
时管理器无条件调用正式地图保存，导致正式地图被当前短会话覆盖。修复采用
两道门禁：

1. 管理器只在 `MAPPING` 模式下调用 `/sentry/slam/save_map`；非 Mapping
   模式记录 `FORMAL_MAP_SAVE_SKIPPED_FOR_NON_MAPPING_MODE`。
2. `slam_node` 当现有地图关键帧多于当前会话且当前会话少于 20 个关键帧时
   拒绝覆盖。

并完成端到端验证：Mapping 停止后地图为
`152`
个关键帧，Fusion 停止后仍为
`152`
个关键帧。当前图有
`215`
条边，其中 64 条真实扫描回环边。

证据：`runs/map_save_safety/RESULT.json`。
