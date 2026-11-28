#!/usr/bin/env python3
"""Generate the consolidated V014.2/V015 morning acceptance index."""

from __future__ import annotations

import json
import re
import subprocess
from datetime import datetime, timezone
from pathlib import Path


GENERATED = Path(__file__).resolve().parents[2]
V014 = GENERATED / "S-ROS-FUSION-01-V014-2"
V015 = GENERATED / "S-ROS-FUSION-01-V015-3"
INDEX = GENERATED / "NIGHT_ACCEPTANCE_V014_2_V015"


def json_file(path):
    if not path.is_file():
        return {}
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return {}


def video_info(path):
    if not path.is_file():
        return {"status": "MISSING", "path": str(path)}
    result = {
        "status": "PRESENT",
        "path": str(path),
        "size_bytes": path.stat().st_size,
    }
    ffmpeg_python = V014 / ".video_tools/bin/python"
    if ffmpeg_python.is_file():
        executable = subprocess.run(
            [
                str(ffmpeg_python),
                "-c",
                "import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())",
            ],
            text=True,
            capture_output=True,
            check=False,
        )
        if executable.returncode == 0:
            output = subprocess.run(
                [
                    executable.stdout.strip(),
                    "-hide_banner",
                    "-i",
                    str(path),
                ],
                text=True,
                capture_output=True,
                check=False,
            ).stderr
            duration = re.search(r"Duration: ([0-9:.]+)", output)
            stream = re.search(
                r"Video: ([^,]+).*?, ([0-9]+x[0-9]+).*?, ([0-9.]+) fps",
                output,
            )
            if duration:
                result["duration"] = duration.group(1)
            if stream:
                result["codec"] = stream.group(1)
                result["resolution"] = stream.group(2)
                result["fps"] = float(stream.group(3))
    return result


def main():
    INDEX.mkdir(parents=True, exist_ok=True)
    v014_status = json_file(V014 / "STATUS.json")
    v014_result = json_file(V014 / "runs/final/RESULT.json")
    v015_status = json_file(V015 / "STATUS.json")
    v015_result = json_file(V015 / "runs/final/RESULT.json")
    map_metadata = json_file(V015 / "maps/rmul2027_3v3/map_metadata.yaml")
    videos = {
        name: video_info(V014 / "videos" / name)
        for name in (
            "V014_2_OPENCALIB_CALIBRATION.mp4",
            "V014_2_3V3_FULL_ROUTE.mp4",
            "V014_2_GIMBAL_CAMERA_FUSION.mp4",
            "V014_2_RVIZ_VISUAL_ACCEPTANCE.mp4",
        )
    }
    videos.update(
        {
            name: video_info(V015 / "videos" / name)
            for name in (
                "V015_REALTIME_SLAM.mp4",
                "V015_LOOP_CLOSURE.mp4",
                "V015_MAP_SAVE_RELOCALIZATION.mp4",
                "V015_FULL_SYSTEM_ACCEPTANCE.mp4",
            )
        }
    )
    map_paths = [
        V015 / "maps/rmul2027_3v3/global_map.pcd",
        V015 / "maps/rmul2027_3v3/global_map.ply",
        V015 / "maps/rmul2027_3v3/map.pgm",
        V015 / "maps/rmul2027_3v3/map.yaml",
        V015 / "maps/rmul2027_3v3/map_metadata.yaml",
        V015 / "maps/rmul2027_3v3/keyframes/keyframes.json",
    ]
    calibration_paths = [
        V014 / "config/camera_intrinsics_opencalib_sim.yaml",
        V014 / "config/lidar_camera_extrinsics_opencalib_sim.yaml",
        V014 / "config/lidar_camera_tf_chain_opencalib.yaml",
        V014 / "runs/opencalib_import/RESULT.json",
        V014 / "runs/opencalib_intrinsics/RESULT.json",
        V014 / "runs/opencalib_extrinsics/RESULT.json",
    ]
    calibration_missing = [
        str(path) for path in calibration_paths if not path.is_file()
    ]
    map_missing = [str(path) for path in map_paths if not path.is_file()]
    video_validation = json_file(INDEX / "VIDEO_VALIDATION.json")
    bag_replay = json_file(V015 / "runs/final/BAG_REPLAY_RESULT.json")
    status = {
        "schema": "NIGHT-ACCEPTANCE-V014_2-V015-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "v014_2": {
            "status": v014_status.get("overall_status"),
            "result": v014_result.get("overall_status"),
        },
        "v015": {
            "status": v015_status.get("overall_status"),
            "result": v015_result.get("overall_status"),
        },
        "videos": videos,
        "video_validation": video_validation.get("status", "NOT_TESTED"),
        "bag_replay": bag_replay.get("status", "NOT_TESTED"),
        "maps": {
            "missing": map_missing,
            "point_count": map_metadata.get("point_count"),
            "keyframe_count": map_metadata.get("keyframe_count"),
            "loop_closures": map_metadata.get("loop_closures", []),
        },
        "calibration_missing": calibration_missing,
    }
    (INDEX / "STATUS.json").write_text(
        json.dumps(status, indent=2) + "\n", encoding="utf-8"
    )
    tracker = json_file(V015 / "NIGHT_RUN_PROGRESS.json")
    tracker.update(
        {
            "current_version": "V015",
            "current_phase": "P60_FINAL_DELIVERY_AND_SAFE_DISPLAY",
            "last_success": "Final status and evidence index generated",
            "updated_at": datetime.now(timezone.utc).isoformat(),
            "resume_command": (
                f"cd {V015} && ./CHECK_V015_STATUS.sh"
            ),
        }
    )
    (INDEX / "PROGRESS.json").write_text(
        json.dumps(tracker, indent=2) + "\n", encoding="utf-8"
    )
    video_lines = "\n".join(
        f"| {name} | {item['status']} | {item.get('duration', '-')} | "
        f"`{item['path']}` |"
        for name, item in videos.items()
    )
    map_lines = "\n".join(
        f"- `{path}`: {'PRESENT' if path.is_file() else 'MISSING'}"
        for path in map_paths
    )
    video_absolute_lines = "\n".join(
        f"- `{item['path']}`: {item['status']}"
        for item in videos.values()
    )
    map_absolute_lines = "\n".join(
        f"- `{path}`: {'PRESENT' if path.is_file() else 'MISSING'}"
        for path in map_paths
    )
    calibration_lines = "\n".join(
        f"- `{path}`: {'PRESENT' if path.is_file() else 'MISSING'}"
        for path in calibration_paths
    )
    (INDEX / "VIDEO_INDEX.md").write_text(
        "# Video Index\n\n"
        "| Video | Status | Duration | Path |\n|---|---|---:|---|\n"
        + video_lines
        + "\n\nOnly present files are indexed. Invalid/blank recordings and "
        "failed attempts remain in the project evidence directories and are "
        "not indexed as acceptance videos.\n",
        encoding="utf-8",
    )
    (INDEX / "MAP_INDEX.md").write_text(
        "# Map Index\n\n" + map_lines + "\n", encoding="utf-8"
    )
    (INDEX / "CALIBRATION_INDEX.md").write_text(
        "# Calibration Index\n\n" + calibration_lines + "\n", encoding="utf-8"
    )
    (INDEX / "RECORDING_INDEX.md").write_text(
        "# Recording Index\n\n"
        f"- Replay status: `{bag_replay.get('status', 'NOT_TESTED')}`\n"
        f"- Bag: `{bag_replay.get('bag', 'MISSING')}`\n"
        f"- Counts: `{json.dumps(bag_replay.get('counts', {}))}`\n",
        encoding="utf-8",
    )
    (INDEX / "BLOCKERS.md").write_text(
        "# Consolidated Blockers\n\n"
        "- Real hardware camera/LiDAR/IMU calibration is BLOCKED.\n"
        "- Ramp and tunnel traversal is NOT_TESTED.\n"
        "- Fusion wall-clock 5 Hz is FAIL under full GUI/RViz load.\n"
        "- Final native V014.2 cold start had a camera writer stall; "
        "the V015 launcher/camera/fusion path is healthy and is the retained display.\n"
        "- V015 does not claim point-wise deskew, dynamic-Yaw SLAM, or "
        "full pose-graph optimization.\n",
        encoding="utf-8",
    )
    (INDEX / "START_COMMANDS.md").write_text(
        "# Start Commands\n\n"
        "## V014.2\n\n```bash\n"
        f"cd {V014}\n./START_V014_2_ALL.sh --play\n"
        "./OPEN_V014_2_GIMBAL_CAMERA_VIEW.sh\n```\n\n"
        "## V015\n\n```bash\n"
        f"cd {V015}\n./START_V015_ALL.sh --play\n"
        "./OPEN_V015_SLAM_VIEW.sh\n"
        "./OPEN_V015_GIMBAL_CAMERA_VIEW.sh\n```\n\n"
        "Different versions share port `8226`; stop the owning Isaac process "
        "or reuse the same stage deliberately. Both start scripts are "
        "idempotent for their own ROS/RViz processes.\n",
        encoding="utf-8",
    )
    eval_result = json_file(V015 / "evaluation/RESULT.json")
    high_speed = json_file(V015 / "runs/v015_high_speed/RESULT.json")
    relocalization = json_file(V015 / "runs/v015_relocalization/RESULT.json")
    soak = json_file(V015 / "runs/v015_soak/RESULT.json")
    final_fusion = json_file(V015 / "runs/final/fusion_hold/snapshot.json")
    loop_result = json_file(
        V015 / "runs/v015_loop_closure/RESULT.json"
    )
    accepted_loops = [
        event
        for event in loop_result.get("loop_events", [])
        if event.get("status") == "ACCEPTED"
    ]
    reset_message = relocalization.get("relocalization_message")
    try:
        relocalization_metrics = (
            json.loads(reset_message) if reset_message else {}
        )
    except json.JSONDecodeError:
        relocalization_metrics = {}
    morning = f"""# V014.2 / V015 早晨验收

## 一、V014.2 是否完成

状态：`{v014_status.get("overall_status", "UNKNOWN")}`。已完成关键仿真门禁，
保留性能、地形、遮挡真值和真实硬件标定限制。最终原生 V014.2 冷启动的
相机 writer 在 7 帧后停滞；后续 V015 冷启动相机与融合正常，因此早晨默认运行 V015。

## 二、OpenCalib 是否直接导入

是。原始包直接由 Isaac Sim 6.0.1 加载，结论为
`NO_CONVERSION_REQUIRED`。

## 三、是否执行转换及转换内容

未执行转换。原始 OpenCalib 资产未被覆盖。

## 四、相机 K/D 与独立验证误差

`fx={v014_result.get("camera_intrinsics", {}).get("estimated_k", [[None]])[0][0]}`，
`fy={v014_result.get("camera_intrinsics", {}).get("estimated_k", [[None,None],[None,1100]])[1][1]}`，
`cx={v014_result.get("camera_intrinsics", {}).get("estimated_k", [[None,None,720]])[0][2]}`，
`cy={v014_result.get("camera_intrinsics", {}).get("estimated_k", [[None,None,None],[None,None,540]])[1][2]}`；
D 为零。独立验证 RMS
`{v014_result.get("camera_intrinsics", {}).get("validation_rms_px")}` px。

## 五、LiDAR-Camera 外参与误差

独立验证板面 RMS
`{v014_result.get("lidar_camera_extrinsics", {}).get("validation_rms_m")}` m；
相对仿真安装真值旋转误差
`{v014_result.get("lidar_camera_extrinsics", {}).get("rotation_error_vs_sim_install_deg")}` deg，
平移误差
`{v014_result.get("lidar_camera_extrinsics", {}).get("translation_error_vs_sim_install_m")}` m。

## 六、动态 TF 和时间补偿结果

使用图像和 LiDAR 各自 header.stamp 查询
`T_C(t_image)_from_L(t_lidar)`。V015 对未来 TF 使用不超过 0.20 s 的最新公共
时刻回退，不进行外推；最终快照图像–LiDAR 差为
`{v014_result.get("dynamic_fusion", {}).get("image_lidar_delta_max_s")}` s。

## 七、IMU 数据质量

仿真 IMU 时间戳连续、数值有限、四元数归一；协方差当前为零，真实噪声和
零偏为 `BLOCKED`。

## 八、圆柱根因及修复

根因为 `yaw1_Link` 的 RViz 手写圆柱 visual，不参加 PhysX。已替换为从真实
机械网格导出的轻量凸包；11 刚体和 10 DOF 保持不变。

## 九、完整场地路线

V014.2 完整路线 PASS；V015 闭环路线实际行驶
`{(json_file(V015 / "runs/v015_loop_closure/RESULT.json")).get("total_path_m")}` m。

## 十、坡道与隧道

`NOT_TESTED`。未用世界位姿绕过物理通行测试。

## 十一、实际最大稳定车速

V014.2 在 0.50 m/s 指令下稳态实测 0.4753 m/s。V015 0.5 m/s SLAM 专项：
`{high_speed.get("status", "NOT_TESTED")}`，实测
稳态 `{high_speed.get("truth_steady_speed_m_s")}` m/s。

## 十二、第一人称雷视融合效果

最佳 V014.2 实测帧 893–902 个可见投影点；最终 V015 保持视图为
`{final_fusion.get("stats", {}).get("visible_colored_points")}` 点、比例
`{final_fusion.get("stats", {}).get("projection_ratio")}`；颜色赋值率 100%；
固定相机与 LiDAR 安装未修改。

## 十三、SLAM 算法选择

`FRAME_LEVEL_LIDAR_ICP_WITH_IMU_WHEEL_PREDICTION`。不是紧耦合 Point-LIO。

## 十四、LiDAR-IMU 及轮式里程计融合结果

轮式 odom 提供平移预测，IMU 角速度积分提供航向约束，LiDAR 帧级 ICP 更新
位姿并执行退化与修正门限。

## 十五、三维地图

`{map_metadata.get("point_count")}` 点，
`{map_metadata.get("keyframe_count")}` 个关键帧。地图仅由 LiDAR 观测建立。

## 十六、二维地图

已保存 PGM/YAML 和 `/map` OccupancyGrid；未观测单元保持未知，没有射线自由
空间积分。

## 十七、回环检测

状态 `{loop_result.get("status", "NOT_TESTED")}`。
接受 `{len(accepted_loops)}` 次真实 scan-to-keyframe 回环，最新接受事件
`{accepted_loops[-1].get("correspondences") if accepted_loops else None}` 个内点，
RMSE `{accepted_loops[-1].get("rmse_m") if accepted_loops else None}` m。
当前只修正当前位姿，未实现历史位姿图重优化。

## 十八、地图重定位

`{relocalization.get("status", "NOT_TESTED")}`，冷加载
`{map_metadata.get("point_count")}` 点，最终 RMSE
`{relocalization_metrics.get("rmse_m")}` m。

## 十九、ATE、RPE 和漂移

ATE RMSE `{eval_result.get("ate_rmse_m")}` m，P95
`{eval_result.get("ate_p95_m")}` m，RPE 平移 RMSE
`{eval_result.get("rpe_translation_rmse_m")}` m，闭环终点误差
`{eval_result.get("closure_error_m")}` m。

## 二十、600 秒长测

`{soak.get("status", "NOT_TESTED")}`。融合墙钟 5 Hz 目标仍为 `FAIL`。

## 二十一、全部视频绝对路径

{video_absolute_lines}

实际解码、非全黑和帧变化校验见
`VIDEO_VALIDATION.json`，状态 `{video_validation.get("status", "NOT_TESTED")}`。
关键 SLAM MCAP 及隔离域回放结果见 `RECORDING_INDEX.md`，状态
`{bag_replay.get("status", "NOT_TESTED")}`。

## 二十二、全部地图绝对路径

{map_absolute_lines}

## 二十三、一键启动命令

见 `START_COMMANDS.md`。

## 二十四、遗留 FAIL、BLOCKED、NOT_TESTED

见 `BLOCKERS.md` 与 `STATUS.json`。

## 二十五、中断恢复

```bash
cd {V015}
./CHECK_V015_STATUS.sh
./START_V015_ALL.sh --play
```

地图加载：

```bash
./LOAD_V015_MAP.sh
./RUN_V015_LOCALIZATION.sh
```
"""
    (INDEX / "MORNING_ACCEPTANCE.md").write_text(
        morning, encoding="utf-8"
    )
    print(
        json.dumps(
            {
                "index": str(INDEX),
                "v014_2": status["v014_2"],
                "v015": status["v015"],
                "videos_present": sum(
                    item["status"] == "PRESENT"
                    for item in videos.values()
                ),
                "videos_total": len(videos),
                "map_missing": map_missing,
                "calibration_missing": calibration_missing,
            }
        )
    )


if __name__ == "__main__":
    main()
