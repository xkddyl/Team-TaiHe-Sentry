#!/usr/bin/env python3
"""Update the combined morning acceptance index with V015.2 evidence."""

from __future__ import annotations

import hashlib
import json
import shutil
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
GENERATED = ROOT.parent
INDEX = GENERATED / "NIGHT_ACCEPTANCE_V014_2_V015"
HISTORY = INDEX / "history_before_v015_2"
V0142 = GENERATED / "S-ROS-FUSION-01-V014-2"
V015 = GENERATED / "S-ROS-FUSION-01-V015"


def load(path, default=None):
    if not path.is_file():
        return default
    return json.loads(path.read_text(encoding="utf-8"))


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    INDEX.mkdir(parents=True, exist_ok=True)
    HISTORY.mkdir(exist_ok=True)
    for name in (
        "MORNING_ACCEPTANCE.md",
        "STATUS.json",
        "PROGRESS.json",
        "VIDEO_INDEX.md",
        "MAP_INDEX.md",
        "CALIBRATION_INDEX.md",
        "BLOCKERS.md",
        "START_COMMANDS.md",
        "SHA256SUMS",
    ):
        source = INDEX / name
        target = HISTORY / name
        if source.is_file() and not target.exists():
            shutil.copy2(source, target)

    final = load(ROOT / "runs/final/RESULT.json", {})
    status = load(ROOT / "docs/history/root_handoff/STATUS.json", {})
    matrix = load(ROOT / "docs/history/root_handoff/TEST_MATRIX.json", {})
    progress = load(ROOT / "docs/history/root_handoff/NIGHT_RUN_PROGRESS.json", {})
    video = load(ROOT / "runs/headless_validation/VIDEO_VALIDATION.json", {})
    v0142_status = load(V0142 / "STATUS.json", {})
    v015_status = load(V015 / "STATUS.json", {})
    now = datetime.now(timezone.utc).isoformat()

    formal_video_paths = (
        V0142 / "videos/V014_2_OPENCALIB_CALIBRATION.mp4",
        V0142 / "videos/V014_2_3V3_FULL_ROUTE.mp4",
        V0142 / "videos/V014_2_GIMBAL_CAMERA_FUSION.mp4",
        V0142 / "videos/V014_2_RVIZ_VISUAL_ACCEPTANCE.mp4",
        V015 / "videos/V015_REALTIME_SLAM.mp4",
        V015 / "videos/V015_LOOP_CLOSURE.mp4",
        V015 / "videos/V015_MAP_SAVE_RELOCALIZATION.mp4",
        V015 / "videos/V015_FULL_SYSTEM_ACCEPTANCE.mp4",
        ROOT / "videos/V015_2_HEADLESS_CAMERA_LIDAR_FUSION_FINAL.mp4",
    )
    videos = [path for path in formal_video_paths if path.is_file()]
    current_video = formal_video_paths[-1]

    maps = []
    for directory in (
        V015 / "maps/rmul2027_3v3",
        ROOT / "maps/rmul2027_3v3_v015_3",
        ROOT / "maps/rmul2027_3v3_v015_3_loop",
    ):
        maps.extend(
            path
            for path in directory.glob("*")
            if path.is_file()
        )
        maps.extend(
            path
            for path in (directory / "keyframes").glob("*")
            if path.is_file()
        )

    status_payload = {
        "schema": "NIGHT-ACCEPTANCE-V014_2-V015-V015_2-002",
        "generated_at": now,
        "latest": "V015.2",
        "v014_2": {
            "status": v0142_status.get("overall_status"),
            "project": str(V0142),
        },
        "v015": {
            "status": v015_status.get("overall_status"),
            "project": str(V015),
        },
        "v015_2": {
            "status": status.get("overall_status"),
            "project": str(ROOT),
            "default_mode": status.get("default_mode"),
            "key_gates": status.get("key_gates"),
            "max_command_planar_speed_m_s": status.get(
                "max_command_planar_speed_m_s"
            ),
            "measured_0p5_steady_speed_m_s": status.get(
                "measured_0p5_steady_speed_m_s"
            ),
            "fusion_output_hz_wall": status.get("fusion_output_hz_wall"),
            "colored_cloud_hz_wall": status.get("colored_cloud_hz_wall"),
            "projection_image_hz_wall": status.get(
                "projection_image_hz_wall"
            ),
        },
        "latest_result": str(ROOT / "runs/final/RESULT.json"),
        "history_before_v015_2": str(HISTORY),
        "video_validation": video.get("status"),
        "maps": [str(path) for path in maps],
        "calibration": {
            "status": "SIMULATION_CALIBRATION_PASS_HARDWARE_BLOCKED",
            "intrinsics": str(ROOT / "config/camera_intrinsics_opencalib_sim.yaml"),
            "extrinsics": str(
                ROOT / "config/lidar_camera_extrinsics_opencalib_sim.yaml"
            ),
        },
    }
    (INDEX / "STATUS.json").write_text(
        json.dumps(status_payload, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    (INDEX / "PROGRESS.json").write_text(
        json.dumps(progress, indent=2) + "\n", encoding="utf-8"
    )

    motion = final.get("motion", {})
    projection = final.get("projection", {})
    soak = final.get("soak", {})
    slam = final.get("slam", {})
    (INDEX / "MORNING_ACCEPTANCE.md").write_text(
        f"""# V014.2 / V015 / V015.2 早晨验收

最新版本为 **V015.2**，默认低资源后台模式为 `HEADLESS_MAPPING`。上一版
V014.2/V015 的完整历史验收内容保存在 `history_before_v015_2/`，未被删除。

## 一、V014.2 是否完成

`{v0142_status.get("overall_status")}`。保留坡道/隧道、独立遮挡真值和真实硬件
标定限制。V014.2 原生冷启动相机问题由 V015/V015.2 的新启动链修复并实测。

## 二、OpenCalib 是否直接导入

是。Isaac Sim 6.0.1 原生加载三套场景并实际 RTX 渲染，无需格式转换。

## 三、是否执行转换及转换内容

未转换。原始 OpenCalib 资产保持不变。

## 四、相机 K/D 与独立验证误差

`fx=1099.98826709795`，`fy=1100.0751482119642`，
`cx=719.222148186272`，`cy=540.2898369874051`，D 为零。
独立验证 RMS `0.065577 px`。运行时 K 与文件最大差
`{projection.get("runtime_k_max_abs_error_px")} px`，容差
`{projection.get("runtime_k_tolerance_px")} px`。

## 五、LiDAR-Camera 外参与误差

平移 `[-0.001893, -0.073648, -0.131143] m`，四元数 xyzw
`[0.560099, 0.537278, 0.437153, -0.454444]`。独立板面验证 RMS
`0.004399 m`，相对仿真安装真值旋转误差 `0.104 deg`、平移误差
`0.003727 m`。

## 六、动态 TF 和时间补偿结果

使用 `odom` 固定参考系执行双时刻查询：
`T_C(image)←L(lidar) = T_C(image)←odom × T_odom←L(lidar)`。
15 状态最大图像/LiDAR 时间差
`{projection.get("max_image_lidar_delta_s")} s`，所有融合产物最大时间戳离散
`{projection.get("max_product_stamp_spread_s")} s`。TF 瞬时失败、重试、最新公共
时刻回退和放弃帧保留在统计中，没有声称零失败。

## 七、IMU 数据质量

仿真 60 Hz、消息墙钟约 34 Hz；有限值检查通过。协方差为零，真实噪声、
零偏和硬件参数继续 `BLOCKED`。

## 八、圆柱根因及修复

根因为 `yaw1_Link` 的 RViz 手写圆柱 visual，不影响 PhysX；已替换为真实机械
网格导出的轻量显示几何。11 刚体、10 DOF 和实际碰撞保持不变。

## 九、完整场地路线

`V015_MAPPING_ROUTE_PASS`；闭合路线 2.025 m，末端回起点附近 0.074 m。
V015.2 原位旋转/复合运动矩阵也通过。

## 十、坡道与隧道

`BLOCKED`，未用世界位姿或缩放机器人伪造通行。

## 十一、实际最大稳定车速

最大平面命令 `0.5 m/s`。当前 V015.2 0.5 m/s SLAM 实测稳态
`{motion.get("current_0p5_slam_steady_speed_m_s")} m/s`，采样 P95
`{motion.get("current_0p5_slam_peak_speed_p95_m_s")} m/s`。轮速反馈上限
`10.5 rad/s`，实测峰值 `{motion.get("current_0p5_peak_wheel_speed_rad_s")} rad/s`。
加速至 0.45 m/s 用时 `{motion.get("current_0p5_acceleration_time_s")} s`，
0.5 m/s 停车距离 `{motion.get("current_0p5_stop_distance_m")} m`。

## 十二、第一人称雷视融合效果

完整输出包括原图、深度着色叠加、仅投影层、32FC1 稀疏深度、有效 Mask、
三维彩色点云、共视点云和统计。15 状态最大可见点
`{projection.get("visible_points_max")}`，最大比例
`{100.0 * projection.get("projection_ratio_max", 0.0):.4f}%`；同姿态比例由
`0.1056%` 提升到 `{100.0 * projection.get("same_pose_ratio_current", 0.0):.4f}%`。

## 十三、SLAM 算法选择

`FRAME_LEVEL_LIDAR_ICP_WITH_IMU_WHEEL_PREDICTION`。不是紧耦合 FAST-LIO2/
Point-LIO；RTX MID-360 代理无可信逐点时间，不声称逐点 deskew。

## 十四、LiDAR-IMU 及轮式里程计融合结果

轮式里程计提供平移预测，IMU 角速度提供航向约束，LiDAR 帧级 ICP 更新位姿。
Ground Truth 只用于离线评价。

## 十五、三维地图

原生 V015.2 地图：`maps/rmul2027_3v3_v015_3/`；闭环地图：
`maps/rmul2027_3v3_v015_3_loop/`，8096 点、3 关键帧。

## 十六、二维地图

PGM/YAML 与 `/map` 已保存。未观测区域保持未知；没有声称射线概率自由空间。

## 十七、回环检测

`V015_LOOP_CLOSURE_PASS`，1 次拒绝、1 次接受；接受事件 RMSE
`{slam.get("loop_rmse_m")} m`，使用真实 scan-to-keyframe ICP，未使用
Ground Truth。

## 十八、地图重定位

`V015_MAP_LOAD_RELOCALIZATION_PASS`，加载 8096 点，ICP RMSE
`0.076612 m`，280 个对应。全局无先验重定位仍未测试。

## 十九、ATE、RPE 和漂移

ATE RMSE `{slam.get("ate_rmse_m")} m`，P95 `{slam.get("ate_p95_m")} m`，
RPE 平移 RMSE `{slam.get("rpe_translation_rmse_m")} m`。

## 二十、600 秒长测

`{soak.get("status")}`，实际墙钟 `{soak.get("wall_duration_s")} s`。相机
`{soak.get("wall_rates_hz", {}).get("camera")} Hz`、LiDAR
`{soak.get("wall_rates_hz", {}).get("lidar")} Hz`、SLAM
`{soak.get("wall_rates_hz", {}).get("slam_odom")} Hz`、彩色点云
`{soak.get("wall_rates_hz", {}).get("colored_points")} Hz`。5 Hz 墙钟融合目标
仍为 `FAIL`。

## 二十一、全部视频绝对路径

见 `VIDEO_INDEX.md`。最新 Headless 相机/LiDAR 视频为：
`{current_video}`。

## 二十二、全部地图绝对路径

见 `MAP_INDEX.md`。

## 二十三、一键启动命令

见 `START_COMMANDS.md`。

## 二十四、遗留 FAIL、BLOCKED、NOT_TESTED

见 `BLOCKERS.md` 和 `{ROOT / "docs/history/root_handoff/TEST_MATRIX.json"}`。

## 二十五、中断恢复

```bash
cd {ROOT}
./CHECK_V015_2_STATUS.sh
./START_V015_2_HEADLESS_MAPPING.sh
```

当前保留进程为 Headless mapping，机器人零平移、零旋转、四轮目标为零。
""",
        encoding="utf-8",
    )
    video_lines = [
        "# Video Index",
        "",
        "| Video | Status | Size | Path |",
        "|---|---|---:|---|",
    ]
    for path in videos:
        status_text = (
            "PASS"
            if path == current_video and video.get("status")
            == "V015_2_FUSION_VIDEO_PASS"
            else "PRESENT"
        )
        video_lines.append(
            f"| `{path.name}` | {status_text} | {path.stat().st_size} | `{path}` |"
        )
    (INDEX / "VIDEO_INDEX.md").write_text(
        "\n".join(video_lines) + "\n", encoding="utf-8"
    )
    map_lines = ["# Map Index", ""]
    map_lines.extend(f"- `{path}`: PRESENT" for path in maps)
    (INDEX / "MAP_INDEX.md").write_text(
        "\n".join(map_lines) + "\n", encoding="utf-8"
    )
    (INDEX / "CALIBRATION_INDEX.md").write_text(
        f"""# Calibration Index

- OpenCalib source: `/home/xkddyl/RoboMaster/OpenCalib_Isaac`
- Import result: `{ROOT / "runs/opencalib_import/RESULT.json"}`
- Intrinsics result: `{ROOT / "runs/opencalib_intrinsics/RESULT.json"}`
- Extrinsics result: `{ROOT / "runs/opencalib_extrinsics/RESULT.json"}`
- Runtime intrinsics: `{ROOT / "config/camera_intrinsics_opencalib_sim.yaml"}`
- Runtime extrinsics: `{ROOT / "config/lidar_camera_extrinsics_opencalib_sim.yaml"}`
- Dataset root: `{ROOT / "calibration/datasets"}`

Simulation calibration gates passed. Real hardware calibration is `BLOCKED`.
""",
        encoding="utf-8",
    )
    (INDEX / "BLOCKERS.md").write_text(
        (ROOT / "docs/history/root_handoff/BLOCKERS.md").read_text(encoding="utf-8")
        + "\n- Video container FPS and real sensor frame rate are reported separately.\n",
        encoding="utf-8",
    )
    (INDEX / "START_COMMANDS.md").write_text(
        f"""# Start Commands

## V015.2 Default: Headless Mapping

```bash
cd {ROOT}
./START_V015_2_HEADLESS_MAPPING.sh
./CHECK_V015_2_STATUS.sh
```

## V015.2 Headless Fusion and Camera Monitor

```bash
cd {ROOT}
./START_V015_2_HEADLESS_FUSION.sh
./OPEN_V015_2_CAMERA_MONITOR.sh
```

## V015.2 GUI/RViz Inspection

```bash
cd {ROOT}
./START_V015_2_GUI_INSPECTION.sh
```

## Stop

```bash
cd {ROOT}
./STOP_V015_2_ALL.sh
```

## Historical validated baselines

See `history_before_v015_2/START_COMMANDS.md` for V014.2/V015 commands.
""",
        encoding="utf-8",
    )

    hashes = []
    for path in sorted(INDEX.glob("*")):
        if path.is_file() and path.name != "SHA256SUMS":
            hashes.append(f"{sha256(path)}  {path.name}")
    (INDEX / "SHA256SUMS").write_text(
        "\n".join(hashes) + "\n", encoding="utf-8"
    )
    print(
        json.dumps(
            {
                "status": "NIGHT_ACCEPTANCE_V015_2_INDEX_UPDATED",
                "index": str(INDEX),
                "latest": "V015.2",
                "videos": len(videos),
                "maps": len(maps),
            }
        )
    )


if __name__ == "__main__":
    main()
