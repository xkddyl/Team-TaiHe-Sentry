# R4 参考工程许可证复核

机器可读清单：
`manifests/V016_REFERENCE_LICENSE_MATRIX.json`。

## 结论

- BIT 根许可证为 Apache-2.0，但模块并不同许可。Point-LIO 内嵌 IKFoM
  GPL-2.0，`ros_interfaces` 声明 GPL-3.0，MINCO planner 声明仍是 TODO，
  MINCO controller 内嵌 qpOASES LGPL-2.1。不得因根许可证而整体视为
  Apache-2.0。
- PolarBear 根仓和多数包声明 Apache-2.0，但 7 个子模块固定在单独提交。
  `livox_ros_driver2` 的 MIT/Livox 组合条款未完成法律级复核；
  `point_lio` 文本为 BSD-3-Clause；其余许可已逐项记录。
- WMJ Git 仓实际只有 README 和 GPL-3.0 LICENSE，核心实现不在仓库，
  兼容性与源码研究保持 `NOT_VERIFIED`。

本轮未复制任何第三方源码、模型、USD、配置或测试。未来导入前必须重新做
文件级许可证审查和书面准入。
