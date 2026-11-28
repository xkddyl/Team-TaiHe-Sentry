# V015.3 物理遮挡点级验证

状态：`V015_3_PHYSICAL_OCCLUSION_PASS`

评价前重新检查了 RTX 深度定义、分辨率、时间戳、光学坐标系、相机内参和
像素方向。RGB 与 RTX 深度的 Product 使用独立 RGB 内容确定像素方向：
`HORIZONTAL_FLIP`。
RTX 深度只用于评价，不输入融合器。

结果：TP=1067，
FP=3，
TN=191，
FN=120；
Precision=0.997196261682243，
Recall=0.8989048020219039，
Leakage=0.015463917525773196，
Visible retention=0.8989048020219039，
UNKNOWN=0.002167630057803468。

旧 V015.2 失败证据已保存在
`runs/occlusion/failures/20261128_identity_reference/`。融合算法采用 LiDAR-only
前景轮廓、边界 UNKNOWN 和二阶段 Z-buffer；没有扩大深度容差来刷有效点。

证据：`runs/occlusion/RESULT.json`、
`runs/occlusion_root_cause/RESULT.json`、
`runs/occlusion_root_cause/OCCLUSION_CONFUSION_MATRIX.png`。
