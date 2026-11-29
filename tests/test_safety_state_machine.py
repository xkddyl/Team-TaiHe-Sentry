from tools.safety_state_machine import (
    SafetyLimits,
    SafetyObservation,
    SafetyStateMachine,
)


LIMITS = SafetyLimits(
    min_x_m=3.5,
    max_x_m=5.8,
    min_y_m=-3.5,
    max_y_m=0.5,
    command_timeout_s=0.5,
    maximum_planar_speed_m_s=0.65,
)


def observation(
    sim_s,
    *,
    x=4.0,
    y=-1.0,
    speed=0.4,
    command_age=0.05,
    targets=(1.0, 1.0, 1.0, 1.0),
    communication=True,
    abnormal=False,
    stop_evidence=True,
):
    return SafetyObservation(
        sim_time_s=sim_s,
        x_m=x,
        y_m=y,
        planar_speed_m_s=speed,
        command_age_s=command_age,
        wheel_targets=targets,
        communication_ok=communication,
        abnormal_exit=abnormal,
        stop_confirmation_available=stop_evidence,
    )


def test_per_sample_corridor_fault_injects_immediate_abort():
    machine = SafetyStateMachine(LIMITS)
    assert machine.start().state == "RUNNING"
    decision = machine.observe(observation(1.0, y=0.51))
    assert decision.state == "FAULT_STOP"
    assert decision.action == "PUBLISH_ZERO_AND_ABORT"
    assert decision.reason == "SAFETY_CORRIDOR_EXCEEDED"


def test_command_timeout_requires_actual_stop_confirmation():
    machine = SafetyStateMachine(LIMITS)
    machine.start()
    decision = machine.observe(observation(1.0, command_age=0.6))
    assert decision.state == "STOP_REQUESTED"
    assert machine.observe(
        observation(1.1, command_age=0.7, speed=0.0, targets=(0, 0, 0, 0))
    ).reason == "STOP_SETTLING"
    assert machine.observe(
        observation(1.6, command_age=0.8, speed=0.0, targets=(0, 0, 0, 0))
    ).state == "STOPPED"


def test_missing_stop_evidence_is_failure_not_pass():
    machine = SafetyStateMachine(LIMITS)
    machine.start()
    machine.request_stop(1.0)
    decision = machine.observe(
        observation(
            1.1,
            speed=0.0,
            targets=(0, 0, 0, 0),
            stop_evidence=False,
        )
    )
    assert decision.state == "STOP_CONFIRMATION_UNAVAILABLE"
    assert decision.action == "TERMINATE_AND_REPORT_FAILURE"


def test_communication_abnormal_exit_and_start_stop_are_idempotent():
    machine = SafetyStateMachine(LIMITS)
    assert machine.start().state == "RUNNING"
    assert machine.start().reason == "IDEMPOTENT_START"
    assert machine.request_stop(1.0).state == "STOP_REQUESTED"
    assert machine.request_stop(1.0).reason == "IDEMPOTENT_STOP"
    machine.reset()
    machine.start()
    assert machine.observe(
        observation(2.0, communication=False)
    ).reason == "COMMUNICATION_FAILURE"
    machine.reset()
    machine.start()
    assert machine.observe(
        observation(3.0, abnormal=True)
    ).reason == "ABNORMAL_PROCESS_EXIT"


def test_watchdog_aborts_when_trajectory_stream_stops():
    machine = SafetyStateMachine(LIMITS)
    machine.start()
    fresh = machine.watchdog(10.2, 10.0)
    assert fresh.action == "CONTINUE"
    stale = machine.watchdog(10.6, 10.0)
    assert stale.action == "PUBLISH_ZERO_AND_ABORT"
    assert stale.reason == "TRAJECTORY_STREAM_STALE"


def test_stale_control_status_causes_fault_stop():
    machine = SafetyStateMachine(LIMITS)
    machine.start()
    decision = machine.observe(
        SafetyObservation(
            sim_time_s=1.0,
            x_m=4.0,
            y_m=-1.0,
            planar_speed_m_s=0.3,
            command_age_s=0.0,
            wheel_targets=(1.0, 1.0, 1.0, 1.0),
            control_status_age_s=0.6,
        )
    )
    assert decision.action == "PUBLISH_ZERO_AND_ABORT"
    assert decision.reason == "CONTROL_STATUS_STALE"


def test_nonfinite_observation_and_time_gap_stop_immediately():
    nan_machine = SafetyStateMachine(LIMITS)
    nan_machine.start()
    nan_decision = nan_machine.observe(
        SafetyObservation(
            sim_time_s=float("nan"),
            x_m=4.0,
            y_m=-1.0,
            planar_speed_m_s=0.2,
            command_age_s=0.0,
            wheel_targets=(1.0, 1.0, 1.0, 1.0),
        )
    )
    assert nan_decision.reason == "NONFINITE_OBSERVATION"
    gap_machine = SafetyStateMachine(LIMITS)
    gap_machine.start()
    assert gap_machine.observe(observation(1.0)).action == "CONTINUE"
    gap_decision = gap_machine.observe(observation(1.6))
    assert gap_decision.reason == "SIM_TIME_DISCONTINUITY"
