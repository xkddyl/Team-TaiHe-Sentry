import json
from pathlib import Path

import numpy as np
import pytest

from tools.analyze_unarmed_swerve import analyze, error_metrics, expected_phases, stop_evidence, write_outputs


@pytest.fixture
def protocol():
    return json.loads((Path(__file__).resolve().parents[1]/'config/unarmed_swerve_experiment.json').read_text())


def synthetic_receipts(protocol):
    """Analytical arrays for analysis-contract tests, never PhysX evidence."""
    rows, phases = [], []
    start = 0.
    for (repeat, name), (command, duration) in expected_phases(protocol).items():
        count = 0
        for local in np.arange(0, duration, .05):
            rows.append(dict(repeat=repeat, phase=name, sim_s=start+float(local), phase_s=float(local),
                             command=list(command), body_twist=list(command), forward=list(command),
                             independent_forward=list(command), target_wheel_rate=[0.]*4, tilt_rad=0.))
            count += 1
        phases.append(dict(repeat=repeat, name=name, start_sim_s=start, end_sim_s=start+duration, sample_count=count))
        start += duration
    execution = dict(execution='COMPLETED', errors=[], phases=phases, zero_velocity_targets=True,
                     fixture_timeline_stopped=True, original_stage_restored=True, original_layer_content_unchanged=True)
    return execution, rows


def test_closed_form_error_metrics_have_physical_units():
    metrics = error_metrics([[3,4,2], [0,0,-2]], [[0,0,0],[0,0,0]])
    assert metrics['translation_rmse_m_s'] == pytest.approx(np.sqrt(12.5))
    assert metrics['yaw_rmse_rad_s'] == 2.
    assert metrics['bias_xyz'] == [1.5,2.,0.]


def test_complete_ideal_receipts_pass_without_claiming_real_robot(protocol):
    execution, rows = synthetic_receipts(protocol)
    result = analyze(protocol, execution, rows)
    assert result['status'] == 'PASS'
    assert not result['missing_phases']
    assert 'NOT_REAL_ROBOT' in result['scope']
    assert all(row['repeats_observed'] == 3 for row in result['repeatability'].values())


@pytest.mark.parametrize('tracking_error', [0., .1])
def test_result_serialization_and_artifacts_preserve_boolean_checks(protocol, tmp_path, tracking_error):
    execution, rows = synthetic_receipts(protocol)
    for row in rows:
        if row['phase'] == 'longitudinal':
            row['body_twist'][0] += tracking_error
    result = analyze(protocol, execution, rows)
    output = tmp_path/'analysis'
    write_outputs(output, result, rows)
    saved = json.loads((output/'RESULT.json').read_text())
    assert saved['status'] == ('FAIL' if tracking_error else 'PASS')
    assert all(type(value) is bool for phase in saved['phases'] for value in phase['checks'].values())
    assert saved == result
    for name in ['summary.csv', 'phase_summary.csv', 'repeatability.csv', 'tracking.png', 'tracking.pdf']:
        assert (output/name).stat().st_size > 0


def test_missing_cases_or_repetitions_never_pass(protocol):
    execution, rows = synthetic_receipts(protocol)
    rows = [row for row in rows if row['repeat'] == 0]
    execution['phases'] = [phase for phase in execution['phases'] if phase['repeat'] == 0]
    result = analyze(protocol, execution, rows)
    assert result['status'] == 'NOT_TESTED'
    assert result['missing_phases']


def test_mathematical_closure_does_not_pass_physx_tracking(protocol):
    execution, rows = synthetic_receipts(protocol)
    for row in rows:
        if row['phase'] == 'longitudinal':
            row['body_twist'][0] += .10
    result = analyze(protocol, execution, rows)
    phase = next(row for row in result['phases'] if row['phase'] == 'longitudinal')
    assert phase['checks']['numerical_closure_only']
    assert not phase['checks']['command_vs_physx_translation']
    assert result['status'] == 'FAIL'


@pytest.mark.parametrize('fault', ['duplicate', 'backward', 'gap', 'nan', 'target', 'short', 'moving'])
def test_stop_evidence_rejects_invalid_terminal_interval(protocol, fault):
    rows = [dict(sim_s=t, phase_s=t, body_twist=[0.,0.,0.], target_wheel_rate=[0.]*4)
            for t in np.arange(0, 2., .05)]
    if fault == 'duplicate': rows[-2]['sim_s'] = rows[-3]['sim_s']
    elif fault == 'backward': rows[-2]['sim_s'] = -1.
    elif fault == 'gap': rows = rows[::4]
    elif fault == 'nan': rows[-1]['body_twist'][0] = float('nan')
    elif fault == 'target': rows[-1]['target_wheel_rate'][0] = 1e-8
    elif fault == 'short': rows = rows[-5:]
    elif fault == 'moving': rows[-1]['body_twist'][2] = .05
    assert stop_evidence(rows, protocol['criteria'], 2.)['status'] != 'PASS'


def test_repeatability_and_tilt_are_independent_gates(protocol):
    execution, rows = synthetic_receipts(protocol)
    for row in rows:
        if row['phase'] == 'longitudinal':
            row['body_twist'][0] += [-.03, 0, .03][row['repeat']]
        if row['phase'] == 'lateral': row['tilt_rad'] = np.radians(5.1)
    result = analyze(protocol, execution, rows)
    assert result['repeatability']['longitudinal']['status'] == 'FAIL'
    assert result['repeatability']['longitudinal']['translation_std_m_s'] == pytest.approx(.03)
    assert not next(row for row in result['phases'] if row['phase']=='lateral')['checks']['tilt']
    assert result['status'] == 'FAIL'


def test_missing_execution_timestamps_return_failure(protocol):
    execution, rows = synthetic_receipts(protocol)
    del execution['phases'][0]['end_sim_s']
    result = analyze(protocol, execution, rows)
    assert result['status'] == 'FAIL'
    assert result['input_errors']


def test_nonfinite_or_reordered_raw_feedback_fails(protocol):
    execution, rows = synthetic_receipts(protocol)
    rows[50]['body_twist'][0] = float('nan')
    rows[100]['sim_s'] = rows[99]['sim_s']
    result = analyze(protocol, execution, rows)
    assert result['status'] == 'FAIL'
    assert len(result['input_errors']) >= 2
