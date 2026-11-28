# V015.4 独立物理遮挡验证

## 1. 结论

本轮状态：`FAIL`。

建立了两个独立的前景/背景遮挡场景。场景 1 达到全部点级门限；场景 2 在
不同遮挡距离、尺寸和相机姿态下出现 `recall=0.5095`，未达到 0.80。该失败
说明算法尚不具备跨场景泛化能力，不能把场景 1 的结果当作通用 PASS。

历史 V015.3 的 `precision=0.997196`、`recall=0.898905`、
`leakage=0.015464` 继续保留，但不能替代本轮独立场景。

## 2. 独立真值

评价真值来自 Isaac RTX `distance_to_image_plane` 和独立 RTX RGB，
不作为融合算法输入。

像素方向不是硬编码，而是由 ROS 原图与独立 RTX RGB 的相关系数选择。

## 3. 场景 1

参数：

- 前景距离 0.42 m；
- 前景宽 0.34 m、高 0.24 m；
- 背景距离 2.55 m；
- 偏轴位置 x=0.10 m、y=-0.03 m。

结果：

| 指标 | 实测 |
|---|---:|
| 评价点 | 1409 |
| TP / FP / TN / FN | 1280 / 0 / 58 / 71 |
| Precision | 1.000000 |
| Recall | 0.947446 |
| Leakage | 0.000000 |
| UNKNOWN 比例 | 0.008445 |
| 图像/点云时间差 | 0.200 s |
| 图像方向相关系数 | 0.983499 |
| 前景镜像质心误差 | 10.162 px |

结果文件：
`runs/occlusion_independent/ind_01_near_off_axis/RESULT.json`。

## 4. 场景 2

参数：

- 前景距离 0.65 m；
- 前景宽 0.50 m、高 0.30 m；
- 背景距离 3.00 m；
- 偏轴位置 x=-0.18 m、y=0.12 m。

结果：

| 指标 | 实测 |
|---|---:|
| 评价点 | 632 |
| TP / FP / TN / FN | 322 / 0 / 0 / 310 |
| Precision | 1.000000 |
| Recall | 0.509494 |
| Leakage | NOT_APPLICABLE（无 TN） |
| UNKNOWN 比例 | 0.023184 |
| 图像方向相关系数 | 0.978311 |
| 前景镜像质心误差 | 10.889 px |

该场景没有任何真实遮挡负例进入评价，同时正例保留率只有 50.95%。这是
场景发射/遮挡几何与当前稀疏 LiDAR 覆盖共同造成的真实泛化失败。

结果文件：
`runs/occlusion_independent/ind_02_mid_left/RESULT.json`。

## 5. 工具修正

历史分析器固定把 RTX 图像视为水平翻转，并在无负例时产生 `inf`。本轮改为：

- 从独立 RGB 相关选择实际像素方向；
- 质心误差使用选择后的方向；
- 分母为零时输出 `null`，不把无定义值写成 PASS；
- 独立结果写入独立目录，不覆盖历史 V015.3 回执。

## 6. 判定

- 场景 1：`PASS`；
- 场景 2：`FAIL`；
- 跨场景泛化：`FAIL`；
- 算法使用独立 RTX 深度作为隐藏输入：`FALSE`；
- 用 UNKNOWN 拒绝全部点换取结果：`FALSE`。

## 7. 复现

修改 `runs/occlusion_independent/VARIANT.json` 后依次执行：

```bash
python3 tools/gui_link.py run-file \
  --file tools/create_v015_2_occlusion_scene.py \
  --allow-remote-exec
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
python3 tools/capture_v015_2_occlusion_fusion.py
python3 tools/analyze_v015_2_occlusion.py
```

## 8. 限制

- 只完成两个人工离线遮挡场景；
- 没有对算法参数进行场景 2 的反复拟合；
- RTX LiDAR 仍为代理扫描；
- 真实工业相机和 LiDAR 硬件遮挡性能仍为 `BLOCKED`。
