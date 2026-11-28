# V015.2 任务10：严格 TF 时间同步

## 结果

`V015_2_DYNAMIC_SYNC_VALIDATION_PASS`。

融合严格使用：

```text
T_C(t_image)_from_L(t_lidar)
= T_C(t_image)_from_odom * T_odom_from_L(t_lidar)
```

严格模式下拒绝旧 TF 回退；`odom` 为连续短时参考系。15 状态实测：

- 最大产品时间戳离散：`0.20000000000000284` s
- 最大图像/LiDAR 差：`0.10000000000000853` s
- TF 质量：`INTERPOLATED` 或 `EXACT_TIME`
- `APPROXIMATE_FALLBACK`：`0`
- TF clamped：`0`
- `fusion_id` 和产品时间戳关联存在。

没有可信逐点时间，因此不声称逐点 deskew。动态像素误差仍为独立 BLOCKED 项。
