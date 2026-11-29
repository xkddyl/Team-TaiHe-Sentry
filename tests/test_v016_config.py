import copy

import yaml

from tools.v016_config import ROOT, expand, validate


def test_v016_config_rejects_ground_truth_input_and_original_host_paths():
    config = {
        "schema": "TAIHE-SENTRY-V016-PROJECT-CONFIG-001",
        "classification": "DEVELOPMENT",
        "layers": {
            "simulation_assets": {},
            "hardware_abstraction": {},
            "algorithms": {},
            "runtime_safety": {},
            "experiment_management": {},
            "quality": {},
        },
        "runtime_profiles": {
            "bad": {"ground_truth_estimator_input": True}
        },
        "paths": {"project_root": "/home/xkddyl/project"},
    }
    errors = validate(config)
    assert any("Ground Truth" in error for error in errors)
    assert any("original-host" in error for error in errors)


def load_valid_config():
    return expand(
        yaml.safe_load(
            (ROOT / "config/v016_project.yaml").read_text(encoding="utf-8")
        )
    )


def test_default_v016_config_is_complete_and_valid():
    assert validate(load_valid_config()) == []


def test_v016_config_rejects_missing_safety_types_and_profiles():
    config = load_valid_config()
    del config["safety"]["nonfinite_values_fault_stop"]
    config["safety"]["sim_time_discontinuity_fault_stop"] = "false"
    config["runtime_profiles"]["headless_mapping"]["camera_render"] = True
    del config["runtime_profiles"]["headless_fusion"]
    config["paths"]["run_root"] = 3
    errors = validate(config)
    assert any("safety" in error for error in errors)
    assert any("headless_mapping camera_render" in error for error in errors)
    assert any("missing runtime profiles" in error for error in errors)
    assert any("paths.run_root" in error for error in errors)


def test_v016_config_rejects_missing_layer_owner_and_policy_categories():
    config = copy.deepcopy(load_valid_config())
    config["layers"]["algorithms"]["owner"] = ""
    config["layers"]["quality"]["packages"] = []
    del config["module_policy"]["frozen"]
    errors = validate(config)
    assert any("algorithms owner" in error for error in errors)
    assert any("quality packages" in error for error in errors)
    assert any("module_policy" in error for error in errors)
