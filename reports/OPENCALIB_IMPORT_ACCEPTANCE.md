# OpenCalib Isaac 原生导入验收

## 结论

状态：`OPENCALIB_RTX_IMPORT_PASS`

OpenCalib 原始包无需格式转换。已使用 Isaac Sim 6.0.1 原生打开并渲染：

- `scenes/Inspection.usda`
- `scenes/Intrinsics.usda`
- `scenes/Joint.usda`

原始包路径：`/home/xkddyl/RoboMaster/OpenCalib_Isaac`。

## 验证结果

- 包内校验文件：565 个通过。
- USD 资产与场景依赖：20 个，unresolved=0。
- 标定板定义：12 套通过。
- 四孔板尺寸：1.2 × 1.2 × 0.03 m。
- 五孔板尺寸：1.1 × 1.1 × 0.03 m。
- `intrinsic_50` / `intrinsic_100` 板面：0.9 × 1.0 × 0.03 m。
- 材质、纹理、UV、静态三角网格碰撞、高度范围和支架固定验证通过。
- Isaac RTX 实际渲染确认四孔、五孔、棋盘纹理、立柱、底座和材质正常。

## 证据

- `runs/opencalib_import/USD_VALIDATION.json`
- `runs/opencalib_import/Inspection_RTX.png`
- `runs/opencalib_import/Intrinsics_RTX.png`
- `runs/opencalib_import/Joint_RTX.png`
- `runs/opencalib_import/RESULT.json`
- `runs/opencalib_import/RTX_SCENES.log`
- `runs/opencalib_import/RTX_SCENES_RETRY.log`

首次截图脚本在文件尚未落盘时读取到 0 字节，已保留失败日志。修正为等待文件真实生成后重试，最终三张截图均为有效 RTX 图像。

