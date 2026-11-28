# V015.4 RViz 动态机械显示与严格 TF 回归

## 1. 结论

RViz 动态显示状态：`PASS_WITH_LIMITS`。

严格 TF 状态：`PASS_WITH_LIMITS`。

实际打开 RViz 窗口并在后台 Fusion 运行期间观察机械 RobotModel、原始
MID-360、相机彩色点云、TF、轮式里程计和第一人称相机/投影。再次发送真实
云台关节命令后，截图像素和关节位置均发生变化，证明不是静态截图。

## 2. 动态证据

第一次稳定显示姿态：

- yaw1_joint ≈ -1.396 rad；
- pitch_joint ≈ 0.141 rad。

第二次命令姿态：

- yaw1_joint ≈ 0.656 rad；
- pitch_joint ≈ -0.094 rad。

实际关节反馈来自 `/sentry/joint_states`。两次 RViz 截图 SHA-256 不同：

- `RVIZ_YAW_PITCH.png`：
  `ee5418b3dcf90f5f4d3f0c36192418c377788184a97cb52d58b5df02288cc000`
- `RVIZ_ALTERNATE_YAW_PITCH.png`：
  `2584401f41fe696734317da8ab205fc4eb0d562dd33384e0e1c56e2b26b6c6f4`

截图内可见 RobotModel、Grid、MID-360 Raw、Camera-Colored MID-360、
Industrial Camera 和 LiDAR Camera Projection。

## 3. TF 树

本次真实 ROS 图包含：

- map ← odom；
- odom ← base_link；
- base_link ← 四个 steer link；
- steer ← wheel link；
- base_link ← yaw1_Link；
- yaw1_Link ← pitch_Link；
- pitch_Link ← camera_link；
- yaw1_Link ← mid360_link；
- mid360_link ← imu_link。

11 刚体对应的动态/静态 TF 链全部可查询。`tools/audit_tf_tree.py`
返回 `V015_TF_AUDIT_PASS`。

## 4. 严格时间

RViz 运行期间 Fusion 回执：

- `state=FUSION_OK`；
- `strict_temporal_mode=true`；
- `tf_quality_camera=INTERPOLATED`；
- `tf_quality_lidar=INTERPOLATED`；
- `approximate_fallback_lookups=0`；
- `tf_clamped_lookups=0`；
- 图像/点云时间差 0.1 s；
- 图像与 CameraInfo 时间差 0.1 s；
- camera visible points 303；
- sparse-depth valid pixels 303；
- occlusion UNKNOWN ratio 0.015。

本次 RViz + 密集点云对 Fusion 性能有明显影响：处理 P95 约 738 ms，
有效 Fusion 频率约 0.588 Hz。严格 TF 没有使用旧帧回退，但运行负载不满足
实时生产配置，因此整体只给 PASS_WITH_LIMITS。

## 5. 进程管理

- RViz 作为独立 ROS 2 客户端启动；
- 关闭 RViz 后后台 Fusion 继续运行；
- 相机监控窗口可被启动，窗口标题为
  `V015.2 LiDAR-Camera Fusion Monitor`；
- 通过项目关闭脚本停止相机监控后，进程退出，Fusion 维持 `RUNNING`；
- 关闭操作未调用宽泛 `pkill`；
- RViz PID 文件用于项目所有权检查。

## 6. 限制

- 当前截图不能替代逐三角面接触和碰撞验证；
- RViz 打开时消息过滤队列曾在高密度点云下出现丢弃；
- 未对每个 Link 自动执行图像级几何比对；
- 真实硬件传感器不在本轮范围内。

## 7. 证据

- `runs/rviz_dynamic/RESULT.json`
- `runs/rviz_dynamic/RVIZ_YAW_PITCH.png`
- `runs/rviz_dynamic/RVIZ_SECOND_POSE.png`
- `runs/rviz_dynamic/RVIZ_ALTERNATE_YAW_PITCH.png`
- `runs/rviz_dynamic/joint_states_yaw.txt`
- `runs/rviz_dynamic/joint_states_alternate.txt`
- `runs/rviz_dynamic/fusion_stats.json`
- `runs/rviz_dynamic/status_after_monitor_close.json`
- `runs/strict_tf/RESULT.json`

## 8. 复现

```bash
./START_V015_3_HEADLESS_FUSION.sh
./OPEN_V015_3_RVIZ.sh
python3 tools/hold_v015_display.py
./tools/capture_v014_rviz.sh runs/rviz_dynamic/RVIZ_YAW_PITCH.png
ros2 topic pub --once /sentry/gimbal_yaw_cmd \
  std_msgs/msg/Float64 '{data: 0.7}'
ros2 topic pub --once /sentry/gimbal_pitch_cmd \
  std_msgs/msg/Float64 '{data: -0.10}'
./tools/capture_v014_rviz.sh runs/rviz_dynamic/RVIZ_ALTERNATE_YAW_PITCH.png
./CLOSE_V015_3_RVIZ.sh
```
