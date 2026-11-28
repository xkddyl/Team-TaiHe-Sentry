# V015.2 任务09：物理遮挡点级验证

## 状态

`V015_2_PHYSICAL_OCCLUSION_FAIL`。

在 session layer 建立前景板与背景平面，使用现有工业相机 RenderProduct 的独立
RTX `distance_to_image_plane` 作为参考；场景不保存回源 USD，完成后删除。

## 实测混淆矩阵

- TP：`1561`
- FP：`105`
- TN：`0`
- FN：`0`
- Precision：`0.9369747899159664`
- Recall：`1.0`
- Leakage：`1.0`

最近一次近距离轴遮挡实验产生 `105` 个 FP，Precision `0.93697`，未达到
`0.95`；由于未得到非零 TN，Leakage 门禁也不能有效通过。原因是近距遮挡容差、
稀疏 LiDAR 与相机视差组合导致前景边界点泄漏。未通过扩大容差掩盖问题。

独立深度、点级 CSV、场景矩阵和真实运行回执均已保留；视频明确标记为真实数据
回放，不冒充实时 GUI 录屏。
