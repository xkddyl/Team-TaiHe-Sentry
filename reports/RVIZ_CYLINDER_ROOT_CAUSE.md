# RViz 灰色圆柱根因与修复

## 根因

异常显示体来源不是 Isaac 物理碰撞，也不是场地几何，而是 V014 系列 RViz 显示 URDF 中的 `yaw1_Link` 简化 visual：

- Link：`yaw1_Link`
- 源码：`tools/author_v014_robot_model.py`
- 几何：`cylinder radius=0.095 m length=0.32 m`
- 用途：仅用于 RViz RobotModel 显示
- 物理影响：无；该 URDF 不进入 PhysX，不参与质量、惯量、关节或碰撞

当前 Isaac Stage 中实际 `yaw1_Link` 视觉网格远大于该简化圆柱，且局部位置也不同。因此圆柱会造成明显误导。

## 修复

从当前 Stage 的实际 `yaw1_Link` 视觉网格采样 345,413 个点，导出轻量凸包：

- 文件：`assets/display/yaw1_display_hull.obj`
- 顶点：213
- 三角面：422
- 导出回执：`runs/rviz_cylinder/YAW1_HULL_EXPORT.json`

RViz URDF 的 `yaw1_Link` visual 已替换为该显示网格。修复未改变：

- Isaac 物理刚体。
- 关节层级。
- 质量与惯量。
- 碰撞体。
- 11 刚体、10 活动 DOF。

## 证据

- 修复前：`runs/baseline_v014_1_snapshot/RVIZ_V014_1_FINAL.png`
- 修复后：`runs/opencalib_fusion/rviz_window_after_cylinder_fix.png`
- 实际视觉几何边界：`runs/rviz_cylinder/YAW1_BOUNDS.json`

