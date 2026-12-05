# Next Action

本轮代码检查点：`7816a81db835fb408aa8a05c7f6c76a7833b5292`；分支 `fix/v016-night-reliability-20261206`。
先读 `reports/NIGHT_20261206_ENGINEERING_REPORT.md` 和 `runs/night_20261206/RESULT.json`。
原 V016 R4 历史回执和人工门禁保持，不合并 main、不发布稳定版本、不启动自主控制。

1. 在具备宿主 PID/loopback 权限的上下文中，只读连接已有 Isaac python_server；核实 PID、cmdline、启动时间、stage、timeline、ROS Bridge。当前沙箱 EPERM 不等于 Isaac 未安装。
2. 按 `runs/night_20261206/assets/recovered_references.json` 处理4处USD绝对引用。保留受信原始字节；衍生层应有来源和独立哈希。获取有效release归档/固定机器人提交后才可完成干净远端恢复。
3. 取得真实传感器发布源、QoS、frame、时间与频率证据前，传感器链继续 NOT_TESTED。
4. 保留机械轴向、实装标定、物理停车、学生答辩及安全审批门禁；不要重建冻结正式地图。

本机复现（只构建/测试，不启动机器人）：

```bash
cd /home/xkddyl/RoboMaster/Taihe-sentry/sentry
source /opt/ros/jazzy/setup.bash
colcon --log-base runs/recheck/log build --base-paths ros2_ws/src \
  --build-base runs/recheck/build --install-base runs/recheck/install --executor sequential
source runs/recheck/install/setup.bash
export ROS_LOG_DIR="$PWD/runs/recheck/ros-log"
export ROS_DOMAIN_ID=174
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -o pythonpath= -p no:cacheprovider
```

本轮已有安装可直接 `source runs/night_20261206/final-install/setup.bash`。
本机 `ros2_ws/install` 是指向该安装目录的链接，仅供旧运维脚本定位；不是另一次构建。
从bundle恢复且尚无传统安装入口时，先为旧运维脚本建立本地链接（已有入口不覆盖）：

```bash
if [ ! -e ros2_ws/install ] && [ ! -L ros2_ws/install ]; then
  ln -s ../runs/recheck/install ros2_ws/install
fi
```

参数采集必须用新目录，防止覆盖旧回执：

```bash
export ROS_LOG_DIR="$PWD/runs/recheck/ros-log"
SENTRY_PARAMETER_RUN_DIR="$PWD/runs/recheck/parameters" bash scripts/capture_runtime_parameters.sh
python3 scripts/check_asset_root.py --output runs/recheck/assets.json
bash CHECK_PROJECT_STATE.sh
```

上层 `Team-TaiHe-Sentry-night-20261206.bundle` 是本地Git恢复入口，`DELIVERY.json`记录最终HEAD/校验。
外部资产、正式地图与安装产物不放入bundle；本机原资产副本及校验来源记录在本轮 evidence 中。
