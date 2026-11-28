# V015.2 任务08：独立动态雷视投影像素精度

## 状态

`V015_2_DYNAMIC_PIXEL_ACCURACY_BLOCKED`。

15 状态测试覆盖静止、Yaw、Pitch、0.2/0.3/0.4/0.5 m/s、横移、旋转和复合
运动，并产生真实 Ground Truth 位移。动态可见点中位数
`373.0`，
最大 `1076`。
图像/LiDAR 最大差 `0.10 s`，产品时间戳最大离散 `0.20 s`。

静态产品完整性为 `V014_2_LIDAR_CAMERA_PROJECTION_PASS`，严格同步为
`V015_2_DYNAMIC_SYNC_VALIDATION_PASS`。

## BLOCKED

独立动态像素 RMS/P95/Max 不可计算：没有与真实点对应的独立移动图像几何真值。
不能把静态内参验证 RMS `0.0656 px` 或板面外参残差 `4.399 mm` 冒充动态投影
误差，也不能让待测投影函数自评价。
