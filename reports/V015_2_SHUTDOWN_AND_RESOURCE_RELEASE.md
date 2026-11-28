# V015.2 任务11：后台管理、窗口关闭与资源释放

## 结果

`V015_2_SHUTDOWN_AND_RESOURCE_RELEASE_PASS`。

相机监控的右上角关闭、`q`、`SIGTERM` 均已实测退出；关闭监控后融合后台继续
运行。状态机区分 STARTING/RUNNING/DEGRADED/STOPPING/STOPPED/ERROR，主动停止
报告 STOPPED。

最终关闭验证：

- GPU：`1481.0`
  MiB -> `16.0`
  MiB
- 可用内存：`22087700480`
  bytes -> `28187430912`
  bytes
- 停止后项目计算进程：`[]`
- 状态：`STOPPED`

停止使用 PID/CWD/命令行所有权校验，没有宽泛 `pkill`。
