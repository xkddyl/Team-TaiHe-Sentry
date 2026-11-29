from tools.motion_stop_guard import evaluate_stop_evidence


def sample(
    sim_s,
    speed,
    targets,
    *,
    actual=None,
    physx_speed=0.0,
    state="COMMANDED_STOP",
    status_age=0.0,
    physx_age=0.0,
):
    return {
        "sim_time_s": sim_s,
        "planar_speed_m_s": speed,
        "wheel_targets": targets,
        "wheel_actual_rad_s": (
            {key: 0.0 for key in targets} if actual is None else actual
        ),
        "physx_planar_speed_m_s": physx_speed,
        "state": state,
        "control_status_age_s": status_age,
        "physx_age_s": physx_age,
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


def test_stop_rejects_stale_status_or_physx_evidence():
    targets = {"fl": 0, "fr": 0, "rl": 0, "rr": 0}
    stale_status = [
        sample(1.0, 0.0, targets, status_age=0.6),
        sample(1.6, 0.0, targets, status_age=0.6),
    ]
    assert (
        evaluate_stop_evidence(stale_status)["reason"]
        == "CONTROL_STATUS_STALE"
    )
    stale_physx = [
        sample(1.0, 0.0, targets, physx_age=0.6),
        sample(1.6, 0.0, targets, physx_age=0.6),
    ]
    assert (
        evaluate_stop_evidence(stale_physx)["reason"]
        == "PHYSX_EVIDENCE_STALE"
    )


def test_stop_requires_physx_and_actual_wheel_velocity_to_be_stopped():
    targets = {"fl": 0, "fr": 0, "rl": 0, "rr": 0}
    moving = [
        sample(1.0, 0.0, targets, physx_speed=0.2),
        sample(1.6, 0.0, targets, physx_speed=0.2),
    ]
    assert evaluate_stop_evidence(moving)["reason"] == "STOP_NOT_OBSERVED"
    spinning = [
        sample(
            1.0,
            0.0,
            targets,
            actual={"fl": 0.0, "fr": 0.0, "rl": 0.2, "rr": 0.0},
        ),
        sample(
            1.6,
            0.0,
            targets,
            actual={"fl": 0.0, "fr": 0.0, "rl": 0.2, "rr": 0.0},
        ),
    ]
    assert evaluate_stop_evidence(spinning)["reason"] == "STOP_NOT_OBSERVED"
