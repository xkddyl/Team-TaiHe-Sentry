# V015.3 快速启动

首次恢复：

```bash
./BOOTSTRAP.sh --download-assets
./CHECK_ENVIRONMENT.sh
./CHECK_PROJECT_STATE.sh
```

建图：

```bash
./START_V015_3_HEADLESS_MAPPING.sh
```

雷视融合：

```bash
./START_V015_3_HEADLESS_FUSION.sh
./OPEN_V015_3_CAMERA_MONITOR.sh
```

状态和安全停止：

```bash
./CHECK_V015_3_STATUS.sh
./STOP_V015_3_ALL.sh
```

继续开发前先读：

- `AGENTS.md`
- `project_memory/CURRENT_STATE.json`
- `project_memory/TASK_QUEUE.json`
- `project_memory/CHECKPOINT.json`
- `project_memory/NEXT_ACTION.md`
