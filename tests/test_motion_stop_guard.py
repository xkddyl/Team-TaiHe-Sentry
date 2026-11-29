from tools.motion_stop_guard import evaluate_stop_evidence


def sample(sim_s, speed, targets):
    return {
        "sim_time_s": sim_s,
        "planar_speed_m_s": speed,
        "wheel_targets": targets,
    }


def test_stop_requires_four_zero_targets_and_measured_hold():
    samples = [
        sample(1.0, 0.2, {"fl": 1, "fr": 1, "rl": 1, "rr": 1}),
        sample(1.1, 0.01, {"fl": 0, "fr": 0, "rl": 0, "rr": 0}),
        sample(1.6, 0.0, {"fl": 0, "fr": 0, "rl": 0, "rr": 0}),
    ]
    result = evaluate_stop_evidence(samples)
    assert result["status"] == "PASS"
    assert result["confirmed_hold_s"] >= 0.4


def test_stop_fails_without_wheel_targets_or_hold():
    assert evaluate_stop_evidence([])["reason"] == "NO_STOP_EVIDENCE"
    incomplete = [
        sample(1.0, 0.0, {"fl": 0, "fr": 0}),
    ]
    assert (
        evaluate_stop_evidence(incomplete)["reason"]
        == "INCOMPLETE_FOUR_WHEEL_EVIDENCE"
    )
    brief = [
        sample(1.0, 0.0, {"fl": 0, "fr": 0, "rl": 0, "rr": 0}),
        sample(1.1, 0.0, {"fl": 0, "fr": 0, "rl": 0, "rr": 0}),
    ]
    assert evaluate_stop_evidence(brief)["reason"] == "STOP_HOLD_TOO_SHORT"
