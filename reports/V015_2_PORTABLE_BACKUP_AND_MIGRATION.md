# V015.2 任务13：原始资产备份与工程迁移

## 状态

`V015_2_PORTABLE_BACKUP_VERIFY_PASS_WITH_LIMITS`。

本地备份位于 `/home/xkddyl/RoboMaster/Engineering_Backups/`，包含原始机器人
可用资产、上游 USD、场地、OpenCalib、硬件资料、可迁移工程和正式验收证据。

原始机器人 SLDASM/SLDPRT/STEP 装配图为 `NOT_PRESENT`；现有 MID-360S STEP
资料已包含。没有把 USD 简化 Mesh 描述为原始 CAD。

迁移验证使用不同绝对路径解压，检查压缩包 SHA-256、USD 引用、纹理、场景、
OpenCalib、ROS 重建、地图、配置和启动脚本，并执行可行的短时冒烟测试。没有
第二台电脑，因此跨设备实机验证仍为 `NOT_TESTED`。

本地备份与源工程位于同一物理盘，不能抵御整盘故障；未经授权未上传第三方资产。
