#!/usr/bin/env python3
"""Build the V015.3 morning acceptance index from actual receipts."""

from __future__ import annotations

import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
GENERATED = ROOT.parent
INDEX = GENERATED / "NIGHT_ACCEPTANCE_V015_3"


def load(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text.rstrip() + "\n", encoding="utf-8")


def main():
    INDEX.mkdir(parents=True, exist_ok=True)
    status = load(ROOT / "docs/history/root_handoff/STATUS.json")
    final = load(ROOT / "runs/final/RESULT.json")
    mapping = load(ROOT / "runs/full_field_mapping/RESULT.json")
    occupancy = load(ROOT / "runs/occupancy_mapping/RESULT.json")
    pose = load(ROOT / "runs/pose_graph_truth_eval/RESULT.json")
    occlusion = load(ROOT / "runs/occlusion/RESULT.json")
    cad = load(ROOT / "runs/cad_inventory/RESULT.json")
    soak = load(ROOT / "runs/v015_2_motion_soak/RESULT.json")
    migration = load(ROOT / "runs/portable_migration/RESULT.json")
    backup_manifest = load(
        Path("/home/xkddyl/RoboMaster/Engineering_Backups/BACKUP_MANIFEST.json")
    )
    rows = "\n".join(
        f"| {key} | {value['status']} | {value['summary']} | "
        f"`{value['evidence']}` |"
        for key, value in status["tasks"].items()
    )
    videos = sorted((ROOT / "videos").glob("V015_3*.mp4"))
    maps = sorted((ROOT / "maps/rmul2027_3v3_v015_3").glob("*"))
    reports = sorted((ROOT / "reports").glob("V015_3*.md"))
    report_links = "\n".join(f"- `{path}`" for path in reports)
    video_links = "\n".join(f"- `{path}`" for path in videos)
    map_links = "\n".join(f"- `{path}`" for path in maps)
    backup_rows = "\n".join(
        f"- {name}: `{row['path']}`; {row['size_bytes']} bytes; SHA-256 `{row['sha256']}`"
        for name, row in backup_manifest["packages"].items()
    )
    morning = f"""# RoboMaster 2027 Sentinel V015.3 明早验收

总体状态：`{status["overall_status"]}`

本版本未达到正式发布门禁。不得把当前结果标记为完整验收通过。

## 一、15 项任务验收表

| 任务 | 状态 | 核心结果 | 证据 |
|---|---|---|---|
{rows}

## 二、补充验收结论

### A. 二维占据地图根因

旧 V015.2 地图 FREE=139、OCCUPIED=40、UNKNOWN=19021，冻结区域覆盖
18.478%。逐关键帧审计确认旧加载/保存链路没有从完整关键帧历史重建占据图。
修复后，历史 151 个关键帧可重建 408 个观测栅格、334 个阈值分类栅格；
优化前 405、优化后 408，重建丢失为 0。但当前完整路线仍是：

- FREE={occupancy["cells"]["free"]}
- OCCUPIED={occupancy["cells"]["occupied"]}
- UNKNOWN={occupancy["cells"]["unknown"]}
- 冻结区域覆盖={occupancy["regional_coverage_fraction"]}

根因包括狭窄重复观测足迹和四层 RTX 扫描代理；没有 CAD 填充未知区域。

### B. 物理遮挡

独立 RTX RGB 与 ROS 图像的相关性以及前景质心共同确认
`HORIZONTAL_FLIP` 像素关联。RTX 深度只用于评价，不输入融合器。

- Precision={occlusion["metrics"]["precision"]}
- Recall={occlusion["metrics"]["recall"]}
- Leakage={occlusion["metrics"]["occlusion_leakage_rate"]}
- UNKNOWN={occlusion["metrics"]["unknown_ratio"]}
- TP/FP/TN/FN={occlusion["counts"]["tp"]}/{occlusion["counts"]["fp"]}/
  {occlusion["counts"]["tn"]}/{occlusion["counts"]["fn"]}

旧 V015.2 `TP=1561, FP=105, TN=0, FN=0` 失败回执仍保留。

### C. 位姿图

同一批 {pose["keyframe_count"]} 个关键帧：

- 优化前 ATE={pose["before"]["ate_rmse_m"]} m
- 优化后 ATE={pose["after"]["ate_rmse_m"]} m
- 图代价 {pose["before"]["graph_cost"]} -> {pose["after"]["graph_cost"]}
- 前后地图对称最近邻 RMSE={pose["map_geometry"]["symmetric_nearest_neighbor_rmse_m"]} m

Ground Truth 只做独立评价，没有进入约束。

### D. LiDAR 扫描

没有旋转安装位姿。500/1000/2000 rays-per-line 的实时点数和角覆盖几乎不变，
证明该属性不是有效的实时扫描开关。RTX 旋转代理不冒充 Livox 非重复扫描。

### E. 原始机械源文件

找到 1 个唯一整机 STEP 和 4 个唯一 MID-360 STEP/STP；SLDASM/SLDPRT
仍为 `NOT_PRESENT`。源文件已在受保护资产归档中，未上传 GitHub。

## 三、实际路线与 SLAM

- 真实 PhysX 路程：`{mapping["truth_path_m"]}` m
- SLAM 路程：`{mapping["slam_path_m"]}` m
- ATE RMSE：`{mapping["ate_rmse_m"]}` m
- ATE P95：`{mapping["ate_p95_m"]}` m
- 时间匹配：`{mapping["time_matched_samples"]}/{mapping["sample_count"]}`
- 回环边：`{len(load(ROOT / "maps/rmul2027_3v3_v015_3/pose_graph.json").get("edges", []))}`
- 位姿图优化次数：`{len(load(ROOT / "maps/rmul2027_3v3_v015_3/pose_graph.json").get("optimizations", []))}`

## 四、长测

- 状态：`{soak.get("status")}`
- 墙钟时长：`{soak.get("wall_duration_s")}` s
- 真实运动路程：`{soak.get("truth_path_m")}` m

## 五、备份与迁移

{backup_rows}

迁移验证状态：`{migration.get("status")}`

迁移范围：`{migration.get("scope")}`

## 六、正式报告

{report_links}

## 七、正式视频

{video_links}

视频均来自实际数据或实际传感器；数据回放已在画面中明确标识，不冒充实时
GUI 录制。

## 八、正式地图

{map_links}

## 九、一键启动

```bash
cd {ROOT}
./START_V015_3_HEADLESS_MAPPING.sh
./START_V015_3_HEADLESS_FUSION.sh
./CHECK_V015_3_STATUS.sh
./STOP_V015_3_ALL.sh
```

## 十、遗留 FAIL/BLOCKED/NOT_TESTED

- 全场地区域覆盖低于 90%。
- 时间匹配低于 95%。
- 相机独立新帧率低于 5 Hz。
- 方向运动 timeout-stop 未通过。
- 动态像素误差缺少独立运动对应，BLOCKED。
- 实机硬件标定缺少参数，BLOCKED。
- 跨设备迁移 NOT_TESTED。
- GitHub remote 未获明确授权，BLOCKED。

## 十一、恢复

从本项目根目录执行：

```bash
export ROS_DOMAIN_ID=57 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
./START_V015_3_HEADLESS_MAPPING.sh
```

详细状态见 `{ROOT / "docs/history/root_handoff/STATUS.json"}`、`{ROOT / "docs/history/root_handoff/TEST_MATRIX.json"}`、
`{ROOT / "docs/history/root_handoff/NIGHT_RUN_PROGRESS.json"}`。
"""
    write(INDEX / "MORNING_ACCEPTANCE.md", morning)
    write(
        INDEX / "STATUS.json",
        json.dumps(status, indent=2, ensure_ascii=False),
    )
    write(
        INDEX / "TEST_MATRIX.json",
        (ROOT / "docs/history/root_handoff/TEST_MATRIX.json").read_text(encoding="utf-8"),
    )
    write(
        INDEX / "PROGRESS.json",
        (ROOT / "docs/history/root_handoff/NIGHT_RUN_PROGRESS.json").read_text(encoding="utf-8"),
    )
    write(
        INDEX / "REPORT_INDEX.md",
        "# V015.3 Report Index\n\n" + report_links,
    )
    write(
        INDEX / "VIDEO_INDEX.md",
        "# V015.3 Video Index\n\n" + video_links,
    )
    write(
        INDEX / "MAP_INDEX.md",
        "# V015.3 Map Index\n\n" + map_links,
    )
    write(
        INDEX / "BACKUP_INDEX.md",
        "# V015.3 Backup Index\n\n" + backup_rows,
    )
    write(
        INDEX / "GITHUB_RELEASE_STATUS.json",
        json.dumps(load(ROOT / "docs/history/root_handoff/GITHUB_RELEASE_STATUS.json"), indent=2),
    )
    write(
        INDEX / "START_COMMANDS.md",
        f"""# Start Commands

```bash
cd {ROOT}
./START_V015_3_HEADLESS_MAPPING.sh
./START_V015_3_HEADLESS_FUSION.sh
./START_V015_3_GUI_INSPECTION.sh
./CHECK_V015_3_STATUS.sh
./STOP_V015_3_ALL.sh
```
""",
    )
    write(
        INDEX / "BLOCKERS.md",
        (ROOT / "docs/history/root_handoff/BLOCKERS.md").read_text(encoding="utf-8"),
    )
    entries = [
        path
        for path in INDEX.rglob("*")
        if path.is_file() and path.name != "SHA256SUMS"
    ]
    sums = []
    for path in sorted(entries):
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        sums.append(f"{digest}  {path.relative_to(INDEX)}")
    write(INDEX / "SHA256SUMS", "\n".join(sums))
    print(json.dumps({
        "status": status["overall_status"],
        "index": str(INDEX),
        "files": len(entries) + 1,
        "created_at": datetime.now(timezone.utc).isoformat(),
    }))


if __name__ == "__main__":
    main()
