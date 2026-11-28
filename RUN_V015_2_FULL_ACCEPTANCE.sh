#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v015_3_common.sh"
cd "$ROOT"

with_soak=0
[[ "${1:-}" == "--with-soak" ]] && with_soak=1

"$ROOT/START_V015_3_HEADLESS_MAPPING.sh"
python3 tools/run_v015_2_full_mapping.py || true
python3 tools/analyze_v015_2_pose_graph.py
python3 tools/analyze_v015_2_occupancy.py || true
python3 tools/run_v014_1_speed_acceptance.py
python3 tools/run_v014_1_swerve_dynamic_test.py || true
python3 tools/run_v015_2_slam_motion_matrix.py || true
python3 tools/audit_tf_tree.py --duration 20
python3 tools/audit_imu.py --duration 20
python3 tools/test_v015_map_reload_relocalization.py --wait 20

"$ROOT/START_V015_3_HEADLESS_FUSION.sh"
"$ROOT/RUN_V015_3_PROJECTION_TEST.sh"
python3 tools/run_v014_2_dynamic_fusion_test.py \
  --session v015_2_dynamic_session_001
python3 tools/analyze_v015_2_fusion_sync.py
python3 tools/analyze_v015_2_dynamic_projection.py
python3 tools/run_v015_2_camera_throughput.py \
  --duration 30 --label full_acceptance
python3 tools/create_v015_2_occlusion_scene.py || true
python3 tools/capture_v015_2_occlusion_fusion.py || true
python3 tools/analyze_v015_2_occlusion.py || true
python3 tools/remove_v015_2_occlusion_scene.py || true
"$ROOT/RECORD_V015_3_ACCEPTANCE_VIDEOS.sh"
python3 tools/validate_v015_2_fusion_video.py

if [[ "$with_soak" == "1" ]]; then
  "$ROOT/START_V015_3_HEADLESS_FUSION.sh"
  python3 tools/run_v015_2_motion_soak.py --duration 600
fi

python3 tools/validate_v015_2_shutdown.py
python3 tools/create_v015_2_replay_videos.py
python3 tools/generate_v015_2_delivery.py
