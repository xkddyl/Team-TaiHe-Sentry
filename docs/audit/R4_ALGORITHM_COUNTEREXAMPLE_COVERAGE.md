# R4 原生产算法反例与测试覆盖边界

## 已有独立反例

| 模块 | 已有证据 | 能证明 | 不能证明 |
| --- | --- | --- | --- |
| 时间预测 | `test_timestamped_predictors_interpolate_without_extrapolation` | 超间隙不外推、正常区间插值 | 真实采集时刻同步 |
| 时间序列 | `test_timestamp_sequence_classifies_duplicate_and_backward` | 重复、回退、epoch 分类 | 跨进程消息真实顺序 |
| SLAM 平面变换 | `test_lidar_origin_uses_pose_rotation_not_base_translation_only` | 平移必须经过姿态旋转 | `base_link` 到 SLAM 平面帧的固定旋转 |
| 占据积分 | `test_occupancy_integrates_only_the_height_band_segment` | 高度带交集与端点语义 | 38 m 历史路线覆盖率 |
| BS 配准 | `test_icp_recovers_known_translation_on_asymmetric_cloud` | 非对称点云的已知平移 | 重复结构或错误对应 |
| 配准质量 | `test_registration_quality_requires_support_and_geometry` | 线状退化会拒绝 | 平面场景全局位姿唯一性 |
| 重复结构 | `test_repeated_structure_produces_ambiguous_equal_rmse` | 小 RMSE 不保证唯一位姿 | 真实场地的错误回环率 |
| 地图重建 | `test_historical_occupancy_rebuild_matches_same_online_observation` | 相同合成输入可一致 | 新同源 Isaac 采集的信息损失 |
| 位姿图 | `test_pose_graph_relative_pose_round_trip` | SE(2) 相对位姿可逆 | ATE 改善或错误回环检测 |

## 仍缺少的独立真值

- 历史 152 关键帧没有 rosbag、逐帧 TF 和机械状态，不能恢复真实传感器原点。
- 重复结构测试只展示相等 RMSE，没有独立全局位姿标签。
- 位姿图目标函数下降不等于 ATE 改善，历史 ATE 仍为约
  `0.256818 m`，冻结门限为 `0.10 m`。
- 轨迹时间匹配仍约 `88.45%`，门限 `95%`。
- 占据地图覆盖率仍约 `22.17%`，门限 `90%`。
- 1440×1080 相机真实新帧仍约 `1.367 Hz`，门限 `5 Hz`。

## 本轮边界

本轮只修复了时间状态混用、停车证据可靠性、地图事务和基础设施缺陷。
没有更换 SLAM、ICP、位姿图、占据地图或融合算法，没有启动运动实验，
也不把任何基础设施测试解释为算法性能提升。
