#!/usr/bin/env python3
"""Offline evaluation of the frozen synthetic fixture; never imports Kit or ROS."""
from __future__ import annotations

import argparse
from collections import defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import tempfile

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def error_metrics(estimate, truth):
    error = np.asarray(estimate, dtype=float) - np.asarray(truth, dtype=float)
    if error.ndim != 2 or error.shape[1] != 3 or not len(error) or not np.isfinite(error).all():
        raise ValueError('metrics require nonempty finite Nx3 arrays')
    return {'bias_xyz': error.mean(axis=0).tolist(),
            'rmse_xyz': np.sqrt(np.mean(error * error, axis=0)).tolist(),
            'translation_rmse_m_s': float(np.sqrt(np.mean(np.sum(error[:, :2] ** 2, axis=1)))),
            'yaw_rmse_rad_s': float(np.sqrt(np.mean(error[:, 2] ** 2)))}


def stop_evidence(rows, criteria, duration):
    """Require a contiguous terminal interval; never sort or fill missing samples."""
    if not rows:
        return {'status': 'NOT_TESTED', 'reason': 'no stop samples', 'hold_s': 0.}
    times = np.array([row['sim_s'] for row in rows], dtype=float)
    if not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        return {'status': 'FAIL', 'reason': 'nonfinite/duplicate/backward stop time', 'hold_s': 0.}
    if rows[-1]['phase_s'] < duration - criteria['max_sample_gap_s']:
        return {'status': 'NOT_TESTED', 'reason': 'stop phase ends before required duration', 'hold_s': 0.}
    first = len(rows)
    for index in range(len(rows)-1, -1, -1):
        row = rows[index]
        twist = np.asarray(row['body_twist'], dtype=float)
        target = np.asarray(row['target_wheel_rate'], dtype=float)
        good = (twist.shape == (3,) and target.shape == (4,)
                and np.isfinite(twist).all() and np.isfinite(target).all()
                and np.linalg.norm(twist[:2]) < criteria['stop_translation_m_s']
                and abs(twist[2]) < criteria['stop_yaw_rad_s'] and np.all(target == 0.))
        if not good or (index+1 < len(rows) and times[index+1]-times[index] > criteria['max_sample_gap_s']+1e-9):
            break
        first = index
    hold = float(times[-1]-times[first]) if first < len(rows) else 0.
    return {'status': 'PASS' if hold+1e-9 >= criteria['stop_hold_s'] else 'FAIL',
            'hold_s': hold, 'terminal_samples': len(rows)-first,
            'reason': 'terminal actual feedback and zero targets' if hold+1e-9 >= criteria['stop_hold_s'] else 'insufficient continuous stopped feedback'}


def expected_phases(protocol):
    expected = {(0, 'settle'): ([0., 0., 0.], 1.)}
    for repeat in range(protocol['protocol']['repetitions']):
        for case in protocol['cases']:
            if not case.get('no_stop_before'):
                expected[(repeat, 'stop_before_'+case['name'])] = ([0., 0., 0.], protocol['protocol']['stop_duration_s'])
            expected[(repeat, case['name'])] = (case['twist'], protocol['protocol']['phase_duration_s'])
        expected[(repeat, 'final_stop')] = ([0., 0., 0.], protocol['protocol']['stop_duration_s'])
    return expected


def analyze(protocol, execution, rows):
    criteria, plan = protocol['criteria'], protocol['protocol']
    expected = expected_phases(protocol)
    grouped, execution_phases = defaultdict(list), {}
    errors = []
    previous_time = None
    previous_key = None
    closed_keys = set()
    for number, row in enumerate(rows, 1):
        try:
            key = (row['repeat'], row['phase'])
            if key not in expected:
                raise ValueError(f'unplanned phase {key}')
            for name, size in [('body_twist', 3), ('command', 3), ('forward', 3),
                               ('independent_forward', 3), ('target_wheel_rate', 4)]:
                values = np.asarray(row[name], dtype=float)
                if values.shape != (size,) or not np.isfinite(values).all():
                    raise ValueError(f'invalid {name}')
            if not all(math.isfinite(float(row[name])) for name in ['sim_s', 'phase_s', 'tilt_rad']):
                raise ValueError('nonfinite sample time/tilt')
            if row['phase_s'] < 0:
                raise ValueError('negative phase time')
            if not np.array_equal(row['command'], expected[key][0]):
                raise ValueError('command differs from frozen case')
            if previous_time is not None and row['sim_s'] <= previous_time:
                raise ValueError('duplicate/backward global simulation time')
            if key != previous_key:
                if key in closed_keys:
                    raise ValueError('phase repeats noncontiguously')
                if previous_key is not None:
                    closed_keys.add(previous_key)
            grouped[key].append(row)
            previous_time, previous_key = row['sim_s'], key
        except (KeyError, TypeError, ValueError) as exc:
            errors.append(f'sample line {number}: {exc}')
    receipts = execution.get('phases', [])
    if not isinstance(receipts, list):
        errors.append('execution phases must be a list')
        receipts = []
    for phase in receipts:
        if not isinstance(phase, dict):
            errors.append('execution phase must be an object')
            continue
        key = (phase.get('repeat'), phase.get('name'))
        if key in execution_phases:
            errors.append(f'duplicate execution phase {key}')
        execution_phases[key] = phase
    missing = [list(key) for key in expected if key not in grouped or key not in execution_phases]
    for key in execution_phases:
        if key not in expected:
            errors.append(f'unplanned execution phase {key}')
    outcomes = []
    cases = {case['name'] for case in protocol['cases']}
    repeat_values = defaultdict(list)
    for key, (command, duration) in expected.items():
        sample = grouped.get(key, [])
        receipt = execution_phases.get(key)
        item = {'repeat': key[0], 'phase': key[1], 'sample_count': len(sample), 'status': 'NOT_TESTED'}
        if not sample or receipt is None:
            outcomes.append(item)
            continue
        phase_times = np.array([row['phase_s'] for row in sample])
        sim_times = np.array([row['sim_s'] for row in sample])
        try:
            elapsed = float(receipt['end_sim_s']) - float(receipt['start_sim_s'])
            timeline_valid = (np.all(np.diff(phase_times) > 0) and
                              np.allclose(sim_times-float(receipt['start_sim_s']), phase_times, rtol=0, atol=1e-7))
            receipt_valid = (receipt['sample_count'] == len(sample) and math.isfinite(elapsed)
                             and elapsed+1e-7 >= duration and timeline_valid)
        except (KeyError, TypeError, ValueError) as exc:
            errors.append(f'invalid execution receipt {key}: {exc}')
            receipt_valid = False
        coverage = (sample[-1]['phase_s'] >= duration-criteria['max_sample_gap_s'] and
                    sample[0]['phase_s'] <= criteria['max_sample_gap_s'] and
                    (len(sim_times) < 2 or np.max(np.diff(sim_times)) <= criteria['max_sample_gap_s']+1e-9))
        tilt = float(np.degrees(max(abs(row['tilt_rad']) for row in sample)))
        checks = {'execution_receipt': receipt_valid, 'phase_coverage': coverage,
                  'tilt': tilt < criteria['max_tilt_deg']}
        item['max_tilt_deg'] = tilt
        if key[1].startswith('stop_before_') or key[1] == 'final_stop':
            item['stop'] = stop_evidence(sample, criteria, duration)
            checks['measured_stop'] = item['stop']['status'] == 'PASS'
        elif key[1] in cases:
            steady = [row for row in sample if row['phase_s'] >= plan['steady_after_s']]
            checks['steady_coverage'] = (len(steady) >= 2 and
                steady[0]['phase_s'] <= plan['steady_after_s']+criteria['max_sample_gap_s'] and
                steady[-1]['phase_s'] >= duration-criteria['max_sample_gap_s'])
            item['steady_sample_count'] = len(steady)
            if steady:
                actual = np.array([row['body_twist'] for row in steady])
                fk = np.array([row['forward'] for row in steady])
                oracle = np.array([row['independent_forward'] for row in steady])
                commands = np.array([row['command'] for row in steady])
                item['command_vs_physx'] = error_metrics(commands, actual)
                item['forward_vs_physx'] = error_metrics(fk, actual)
                item['independent_vs_forward'] = error_metrics(oracle, fk)
                for comparison in ['command_vs_physx', 'forward_vs_physx']:
                    metrics = item[comparison]
                    checks[comparison+'_translation'] = metrics['translation_rmse_m_s'] <= criteria['steady_translation_rmse_m_s']
                    checks[comparison+'_yaw'] = metrics['yaw_rmse_rad_s'] <= criteria['steady_yaw_rmse_rad_s']
                # Compare numerical twists as linear velocity vectors at the
                # four ideal wheel centres, so the frozen m/s tolerance applies.
                delta = oracle-fk
                g = protocol['geometry']
                vectors = [delta[:, :2]+delta[:, 2:3]*np.array([-y, x])
                           for x in [-g['half_length_m'], g['half_length_m']]
                           for y in [-g['half_width_m'], g['half_width_m']]]
                vector_error = float(max(np.linalg.norm(v, axis=1).max() for v in vectors))
                item['numerical_wheel_vector_max_error_m_s'] = vector_error
                checks['numerical_closure_only'] = vector_error <= criteria['numerical_vector_error_m_s']
                item['mean_physx_twist'] = actual.mean(axis=0).tolist()
                repeat_values[key[1]].append(item['mean_physx_twist'])
        # NumPy reductions/comparisons return np.bool_; the report contract
        # requires JSON booleans, not strings or a permissive encoder fallback.
        item['checks'] = {name: bool(value) for name, value in checks.items()}
        item['status'] = 'PASS' if all(checks.values()) else 'FAIL'
        outcomes.append(item)
    repeat_summary = {}
    for name in sorted(cases):
        values = np.array(repeat_values.get(name, []))
        complete = len(values) == plan['repetitions']
        row = {'repeats_observed': len(values), 'repeats_required': plan['repetitions'], 'status': 'NOT_TESTED'}
        if len(values) >= 2:
            sd = values.std(axis=0, ddof=1)
            row.update(mean_of_repeat_means=values.mean(axis=0).tolist(),
                       sample_std_of_repeat_means=sd.tolist(),
                       translation_std_m_s=float(np.linalg.norm(sd[:2])), yaw_std_rad_s=float(sd[2]))
            row['status'] = ('PASS' if complete and row['translation_std_m_s'] <= criteria['repeat_mean_translation_std_m_s']
                             and row['yaw_std_rad_s'] <= criteria['repeat_mean_yaw_std_rad_s'] else 'FAIL' if complete else 'NOT_TESTED')
        repeat_summary[name] = row
    execution_checks = {'completed': execution.get('execution') == 'COMPLETED',
                        'no_execution_errors': execution.get('errors') == [],
                        'zero_target_requested': execution.get('zero_velocity_targets') is True,
                        'fixture_timeline_stopped': execution.get('fixture_timeline_stopped') is True,
                        'original_stage_restored': execution.get('original_stage_restored') is True,
                        'original_layer_content_unchanged': execution.get('original_layer_content_unchanged') is True}
    failed = (errors or not all(execution_checks.values()) or any(row['status'] == 'FAIL' for row in outcomes)
              or any(row['status'] == 'FAIL' for row in repeat_summary.values()))
    complete = not missing and all(row['status'] == 'PASS' for row in repeat_summary.values())
    return {'schema': 'UNARMED-SWERVE-ANALYSIS-001', 'status': 'FAIL' if failed else 'PASS' if complete else 'NOT_TESTED',
            'scope': 'SYNTHETIC_UNARMED_PHYSX_FIXTURE_ONLY_NOT_REAL_ROBOT_APPROVAL',
            'criteria': criteria, 'missing_phases': missing, 'input_errors': errors,
            'execution_checks': execution_checks, 'phases': outcomes, 'repeatability': repeat_summary,
            'metric_convention': 'error = first named signal minus second; translation RMSE is RMS Euclidean XY error; yaw is rad/s; repeat std uses ddof=1',
            'limits': ['Mathematical forward/oracle closure is separate from physical tracking accuracy',
                       'No hardware calibration, actuator deployment, physical robot stopping or Sentry autonomy acceptance',
                       'Targets are not measured stop evidence; stop verdict uses terminal PhysX feedback and temporal continuity']}


def write_outputs(output, result, rows):
    """Write a new directory; raw run inputs are never overwritten."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    output = Path(output)
    if output.exists():
        raise FileExistsError(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    staging = Path(tempfile.mkdtemp(prefix='.swerve-analysis-', dir=output.parent))
    try:
        (staging/'RESULT.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
        with (staging/'summary.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['repeat', 'phase', 'comparison', 'status', 'samples', 'bias_vx_m_s', 'bias_vy_m_s', 'bias_yaw_rad_s',
                             'rmse_vx_m_s', 'rmse_vy_m_s', 'rmse_yaw_rad_s', 'translation_rmse_m_s'])
            for phase in result['phases']:
                for name in ['command_vs_physx', 'forward_vs_physx', 'independent_vs_forward']:
                    if name in phase:
                        m = phase[name]
                        writer.writerow([phase['repeat'], phase['phase'], name, phase['status'], phase.get('steady_sample_count', 0),
                                         *m['bias_xyz'], *m['rmse_xyz'], m['translation_rmse_m_s']])
        with (staging/'phase_summary.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['repeat', 'phase', 'status', 'sample_count', 'max_tilt_deg', 'stop_status', 'stop_hold_s'])
            for row in result['phases']:
                writer.writerow([row['repeat'], row['phase'], row['status'], row['sample_count'],
                                 row.get('max_tilt_deg'), row.get('stop', {}).get('status'), row.get('stop', {}).get('hold_s')])
        with (staging/'repeatability.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['case', 'status', 'repeats', 'mean_vx_m_s', 'mean_vy_m_s', 'mean_yaw_rad_s',
                             'std_vx_m_s', 'std_vy_m_s', 'std_yaw_rad_s', 'translation_std_m_s'])
            for name, row in result['repeatability'].items():
                writer.writerow([name, row['status'], row['repeats_observed'],
                                 *row.get('mean_of_repeat_means', [None]*3),
                                 *row.get('sample_std_of_repeat_means', [None]*3), row.get('translation_std_m_s')])
        fig, axes = plt.subplots(3, 1, figsize=(15, 9), sharex=True)
        good = [row for row in rows if all(key in row for key in ['sim_s', 'command', 'forward', 'body_twist'])]
        if good:
            t = np.array([row['sim_s'] for row in good])
            for component, axis in enumerate(axes):
                for key, label, style in [('command', 'Command', '--'), ('forward', 'Wheel feedback FK', ':'), ('body_twist', 'PhysX body feedback', '-')]:
                    axis.plot(t, [row[key][component] for row in good], style, label=label, linewidth=1)
                axis.set_ylabel(['vx (m/s)', 'vy (m/s)', 'yaw rate (rad/s)'][component])
                axis.grid(alpha=.25)
            axes[0].legend(loc='upper right')
            for index, row in enumerate(good):
                if index == 0 or (row['repeat'], row['phase']) != (good[index-1]['repeat'], good[index-1]['phase']):
                    axes[0].axvline(row['sim_s'], color='gray', alpha=.2)
                    axes[0].text(row['sim_s'], 1.01, f"{row['repeat']}:{row['phase']}", rotation=90,
                                 transform=axes[0].get_xaxis_transform(), fontsize=5, va='bottom')
        axes[-1].set_xlabel('Simulation time (s)')
        fig.suptitle('Synthetic unarmed fixture: command, measured-wheel FK and independent PhysX feedback')
        fig.tight_layout(rect=(0, 0, 1, .85))
        fig.savefig(staging/'tracking.png', dpi=180)
        fig.savefig(staging/'tracking.pdf')
        plt.close(fig)
        staging.rename(output)
    finally:
        if staging.exists():
            shutil.rmtree(staging)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path, help='New directory, default RUN/analysis')
    args = parser.parse_args()
    paths = {name: args.run/name for name in ['PROTOCOL.json', 'EXECUTION.json', 'samples.jsonl']}
    protocol = json.loads(paths['PROTOCOL.json'].read_text())
    execution = json.loads(paths['EXECUTION.json'].read_text())
    rows = [json.loads(line) for line in paths['samples.jsonl'].read_text().splitlines() if line.strip()]
    result = analyze(protocol, execution, rows)
    frozen_path = ROOT/'config/unarmed_swerve_experiment.json'
    result['protocol_matches_frozen_config'] = protocol == json.loads(frozen_path.read_text())
    if not result['protocol_matches_frozen_config']:
        result['status'] = 'FAIL'
        result['input_errors'].append('run protocol differs from frozen experiment config')
    result['inputs_sha256'] = {name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in paths.items()}
    result['analyzer_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    write_outputs(args.output or args.run/'analysis', result, rows)
    print(json.dumps({'status': result['status'], 'missing_phases': result['missing_phases'], 'output': str(args.output or args.run/'analysis')}))
    raise SystemExit(0 if result['status'] == 'PASS' else 1)


if __name__ == '__main__':
    main()
