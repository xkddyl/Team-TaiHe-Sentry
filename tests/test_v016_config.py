from tools.v016_config import validate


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
