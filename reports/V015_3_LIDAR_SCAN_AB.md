# V015.3 LiDAR 扫描配置 A/B

状态：`V015_3_LIDAR_SCAN_AB_INCONCLUSIVE_PROPERTY_NO_EFFECT`

未改变传感器安装变换。相同姿态测试 500、1000、2000 rays/line。三组的平均
返回点数和角覆盖近乎相同，说明该 USD 属性不是实时扫描模式开关。基线 500
已恢复。结论为不能根据这组实验旋转安装位姿，也不得把 RTX 旋转代理描述为
真实 Livox 非重复扫描。

详细数据：`runs/lidar_scan_ab/RESULT.json` 和 `scan_ab.csv`。
