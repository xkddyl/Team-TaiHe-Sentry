"""Independent geometric counterexamples and frozen laboratory constraint checks."""
import copy
import json
import math
from pathlib import Path

import numpy as np
import pytest

from tools.unarmed_navigation_experiment import astar, clear_segment, MPC, Reference

ROOT = Path(__file__).resolve().parents[1]


def map_config():
    return {'bounds': [-10., -10., 10., 10.], 'obstacles': [[0., 0., 1., 1.]],
            'robot_radius_m': .2, 'planning_margin_m': 0., 'grid_m': .1,
            'start': [-1., -1.], 'goal': [2., 2.]}


def test_corner_grazing_between_samples_is_rejected():
    c = map_config()
    # The closest point is strictly between all former 2 cm sample positions.
    center = np.array([-1., -1.]) * (.2 - 1e-5) / math.sqrt(2)
    tangent = np.array([-1., 1.]) / math.sqrt(2)
    a, b = center - .013 * tangent, center + .023 * tangent
    assert not clear_segment(a, b, c)
    assert not clear_segment(b, a, c)


def test_rounded_corner_is_not_replaced_by_conservative_square():
    c = map_config()
    # This segment is inside the expanded AABB but outside the radius-.2 disk.
    assert clear_segment([-.19, -.19], [-.18, -.18], c)
    assert not clear_segment([-.13, -.13], [-.12, -.12], c)


@pytest.mark.parametrize('a,b,expected', [
    ([-1., .5], [2., .5], False),
    ([-1., -.3], [2., -.3], True),
    ([.5, .5], [.5, .5], False),
    ([-.3, -.3], [-.3, -.3], True),
    ([-9.9, -1.], [-9.9, 1.], False),
])
def test_segment_obstacles_degenerate_and_boundary(a, b, expected):
    assert clear_segment(a, b, map_config()) is expected


def test_disconnected_map_and_occupied_zero_length_route_are_rejected():
    c = map_config()
    c.update(bounds=[0., 0., 2., 2.], obstacles=[[.9, 0., 1.1, 2.]],
             start=[.5, 1.], goal=[1.5, 1.], robot_radius_m=.1)
    with pytest.raises(RuntimeError):
        astar(c)
    c.update(start=[1., 1.], goal=[1., 1.])
    with pytest.raises(RuntimeError):
        astar(c)


def test_reference_and_mpc_keep_frozen_velocity_and_acceleration_constraints():
    c = json.loads((ROOT / 'config/unarmed_navigation_experiment.json').read_text())
    reference = Reference(np.array([[1., 1.], [2., 2.]]), c['reference_peak_speed_m_s'])
    for t in np.linspace(0., reference.knots[-1], 31):
        _, velocity = reference.at(t)
        assert np.linalg.norm(velocity) <= c['reference_peak_speed_m_s'] + 1e-12
    mpc = MPC(c)
    previous = np.array([.1, -.1])
    command, _ = mpc.command(np.array([1., 1.]), previous, reference, 1.)
    assert np.max(np.abs(command)) <= c['control_component_bound_m_s'] + 1e-8
    assert np.max(np.abs(command - previous)) <= c['control_acceleration_bound_m_s2'] * c['dt_s'] + 1e-8


def test_zero_radius_still_rejects_interior_but_allows_boundary_contact():
    c = map_config(); c['robot_radius_m'] = 0.
    assert not clear_segment([-1., .5], [2., .5], c)
    assert not clear_segment([.5, .5], [.5, .5], c)
    assert clear_segment([-1., 0.], [2., 0.], c)


def test_nonfinite_geometry_cannot_be_reported_clear():
    c = map_config()
    for value in [float('nan'), float('inf'), -float('inf')]:
        assert not clear_segment([value, -1.], [2., -1.], c)


def test_frozen_map_path_matches_independent_dense_clearance_checks():
    from tools.unarmed_navigation_experiment import clearance
    c = json.loads((ROOT / 'config/unarmed_navigation_experiment.json').read_text())
    path, _, _ = astar(c)
    np.testing.assert_allclose(path[0], c['start'], atol=1e-12)
    np.testing.assert_allclose(path[-1], c['goal'], atol=1e-12)
    for a, b in zip(path[:-1], path[1:]):
        assert clear_segment(a, b, c, c['planning_margin_m'])
        assert min(clearance(a*(1-t)+b*t, c) for t in np.linspace(0., 1., 1001)) >= c['planning_margin_m']


def test_terminal_state_and_final_collision_are_present_in_trace(tmp_path, monkeypatch):
    import tools.unarmed_navigation_experiment as module
    c = json.loads((ROOT / 'config/unarmed_navigation_experiment.json').read_text())
    # A small synthetic receipt test, separate from the unchanged experiment map.
    c.update(start=[1., 1.], goal=[1., 1.], obstacles=[], dt_s=1., mpc_horizon=2, seeds=[0])
    c['criteria']['max_sim_s'] = 10.

    class LastStepDisturbance:
        def __init__(self):
            self.calls = 0

        def normal(self, *args):
            self.calls += 1
            return np.array([10., 0.]) if self.calls == 5 else np.zeros(2)

    monkeypatch.setattr(module.np.random, 'default_rng', lambda seed: LastStepDisturbance())
    result = module.experiment(c, tmp_path / 'terminal')
    for metrics in result['runs']:
        data = np.loadtxt(tmp_path / 'terminal' / metrics['trace'], delimiter=',')
        assert metrics['terminal_error_m'] == pytest.approx(np.linalg.norm(data[-1, 1:3] - c['goal']))
        assert metrics['collision_samples'] == int(np.count_nonzero(data[:, 10] < 0)) == 1
        assert metrics['actual_path_length_m'] == pytest.approx(np.linalg.norm(np.diff(data[:, 1:3], axis=0), axis=1).sum())
        assert metrics['actual_path_length_m'] == pytest.approx(10.)
        assert data[-1, 0] == 5.
        assert data[-1, 13] == 0 and np.all(data[:-1, 13] == 1)
        assert not metrics['pass']
