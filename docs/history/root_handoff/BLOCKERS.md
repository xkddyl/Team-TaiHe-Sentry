# V015.4 Blockers

## 导航专项实际限制

当前固定MPC在0.4s观测延迟条件未达标；尚未实施延迟补偿。三图/五种子不证明普遍优越性；上游算法只作源码与论文研究。无实车、感知导航或自主执行链验收。

见 `reports/NAVIGATION_STUDY_20261206_REPORT.md` 和 `runs/navigation_study_20261206/RESULT.json`。

## 2026-12-06 当前验证边界

平面夹具运动学通过；箱体地面接触内部原因未证明，原失败保留。导航仅合成地图/理想状态/离散plant，非真实感知或连续安全验收。真实机械、标定、物理停车与安全审核仍人工门禁。下方较早阻塞属于历史记录，当前状态以本轮RESULT及报告为准。

报告：`reports/KINEMATICS_NAV_20261206_ENGINEERING_REPORT.md`。

## V016-R4

- R4-01/R4-07: mechanical axis, student defense, responsible-owner signature
  and safety approval remain `PENDING_HUMAN_REVIEW`.
- R4-06: the current local `assets/external/robot/Sentry_fixed_2` symlink
  resolves outside the configured asset root; the strengthened policy blocks it.
- R4-13: multiple BIT and PolarBear modules have TODO or `NOASSERTION` license
  status; no code may be imported.
- Physical stop, Isaac full communication, hardware calibration and
  cross-device recovery remain `NOT_TESTED`.

- V016 R3-01: physical `base_link -> SLAM planar frame` conversion remains
  PENDING_HUMAN_REVIEW.
- V016 R3-05: repeated-structure ICP ambiguity remains OPEN_NOT_VERIFIED.
- V016: human review/release gate is BLOCKED by unsigned human-review rows.
- V016: `ffmpeg` is missing from PATH; video codec/generation acceptance is
  BLOCKED until the approved environment setup installs it.
- V016: no second physical computer was available, so cross-device recovery and
  a complete clean-machine package installation remain NOT_TESTED.
- V015.4-R2: physical `base_link` is approximately local `-Y` up, but SLAM consumes
  base-frame points with a Z-up X-Y planar pose. `base_link -> SLAM` frame
  review is blocking C01/C04.
- V015.4-R2: the 152 formal keyframes have no rosbag2, acquisition-time TF, or
  mechanical-state records for historical ray-origin reconstruction.
- V015.4-R2: controlled Isaac safety/stop injection remains pending human
  safety review.
- V015.4-R2: repeated-structure and false-loop ICP validation remains pending.
- V015.4-R1: historical occupancy origins are absent from all 152 formal keyframes.
- V015.4-R1: the historical 3.07x experiment has no effective configuration or source-commit snapshot.
- V015.4-R1: coordinate math, SLAM timing, TF/Ground Truth semantics, ICP degeneracy, occupancy model, control safety and research design remain PENDING_HUMAN_REVIEW.
- V015.4-R1: live in-simulation stop confirmation, communication-loss injection and process-abort injection were NOT_TESTED because new long motion requires human safety review.
- P0 occupancy full-field coverage remains 22.17%, below 90%.
- P0 multi-region mapping safety gate failed at y=0.503269 m and stopped.
- P0 camera true new-frame rate is 1.367 Hz, below 5 Hz.
- P1 independent occlusion generalization failed in scene 2.
- P1 independent dynamic projection pixel truth remains BLOCKED.
- Cross-device recovery remains NOT_TESTED.
- Real hardware calibration remains BLOCKED.
- Native SolidWorks SLDASM/SLDPRT source files remain NOT_PRESENT.
- This branch has not passed a fresh 600-second full-system motion soak.

## 2026-12-06 当前补充（上文为历史记录）

隔离树10项资产清单和17个正式地图文件通过校验，原根外链接已避免；但4处USD宿主绝对引用未闭合，5个缓存归档hash不符、第6缺失。现有Isaac PID/stage无法通过当前沙箱只读查询，socket EPERM；无需据此重装或启动第二实例。机械/物理/人工门禁保留。详细文件及哈希见 runs/night_20261206/assets/。
