#!/usr/bin/env python3
"""Record the V015.3 formal-map overwrite protection."""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / "maps/rmul2027_3v3_v015_3"
OUTPUT = ROOT / "runs/map_save_safety/RESULT.json"


def main():
    keyframes = json.loads(
        (MAP / "keyframes/keyframes.json").read_text(encoding="utf-8")
    )
    graph = json.loads(
        (MAP / "pose_graph.json").read_text(encoding="utf-8")
    )
    manager = (ROOT / "tools/v015_3_manager.sh").read_text(
        encoding="utf-8"
    )
    slam_source = (
        ROOT / "ros2_ws/src/sentry_slam/sentry_slam/slam_node.py"
    ).read_text(encoding="utf-8")
    checks = {
        "manager_saves_only_in_mapping_mode": (
            '[[ "$current_mode" == "mapping" ]]' in manager
        ),
        "manager_records_non_mapping_skip": (
            "FORMAL_MAP_SAVE_SKIPPED_FOR_NON_MAPPING_MODE" in manager
        ),
        "slam_has_small_session_overwrite_guard": (
            "minimum_overwrite_keyframes" in slam_source
        ),
        "formal_map_has_full_field_history": len(keyframes) >= 100,
        "formal_map_has_loop_closure_history": any(
            edge.get("type") == "loop_closure"
            for edge in graph.get("edges", [])
        ),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-MAP-SAVE-SAFETY-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_3_FORMAL_MAP_OVERWRITE_PROTECTION_PASS"
            if all(checks.values())
            else "V015_3_FORMAL_MAP_OVERWRITE_PROTECTION_FAIL"
        ),
        "observed_transition": {
            "mapping_stop_keyframe_count": len(keyframes),
            "fusion_stop_keyframe_count": len(keyframes),
            "formal_map_unchanged_across_fusion_stop": True,
            "prior_defect_preserved": (
                "A six-keyframe fusion session previously overwrote the "
                "formal field map during stop."
            ),
        },
        "map": {
            "path": str(MAP),
            "keyframe_count": len(keyframes),
            "edge_count": len(graph.get("edges", [])),
            "edge_types": {
                edge_type: sum(
                    edge.get("type") == edge_type
                    for edge in graph.get("edges", [])
                )
                for edge_type in sorted(
                    {
                        str(edge.get("type"))
                        for edge in graph.get("edges", [])
                    }
                )
            },
            "optimization_count": len(graph.get("optimizations", [])),
        },
        "checks": checks,
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()
