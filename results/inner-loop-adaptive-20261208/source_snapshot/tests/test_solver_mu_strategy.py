"""Isolated barrier-policy checks without changing model or control limits."""
from copy import deepcopy
import json
from pathlib import Path

import numpy as np
import pytest

from drone_following.controller import SolveFailure
from drone_following.state import CarState, DroneState
from drone_following.tracking_mpc import TrackingMPCController


ROOT = Path(__file__).resolve().parents[1]


def configuration():
    return json.loads((ROOT/'configs/framing_inner_loop_adaptive.json').read_text())


def controller(strategy='adaptive'):
    cfg = configuration()
    settings = dict(cfg['tracking_mpc'], **cfg['framing_mpc'])
    if strategy == 'default':
        settings.pop('solver_mu_strategy')
    else:
        settings['solver_mu_strategy'] = strategy
    return TrackingMPCController(horizon=3, dt=.1, visibility_target='box',
                                 following_objective='region', **settings)


def solve(c, altitude=6.345691897859984):
    prediction = tuple(CarState(k*.1, [.4*k, 0., 0.], [4., 0., 0.], .03*k) for k in range(4))
    return c.solve(DroneState([-12., 0., altitude], [4., 0., 0.], .2), prediction,
                   attitude_rpy=[-.02, .03, .2], body_angular_velocity=[.1, -.05, .3],
                   yaw_reference=.27)


@pytest.mark.parametrize('strategy', ['automatic', '', None, 1])
def test_invalid_solver_strategy_rejected(strategy):
    with pytest.raises(ValueError, match='Solver mu strategy'):
        controller(strategy)


def test_configuration_changes_only_barrier_strategy():
    original = json.loads((ROOT/'configs/framing_inner_loop.json').read_text())
    adaptive = configuration()
    assert adaptive['tracking_mpc'].pop('solver_mu_strategy') == 'adaptive'
    assert adaptive == original


def test_default_and_explicit_monotone_have_same_accepted_solution():
    default, explicit = controller('default'), controller('monotone')
    a, b = solve(default), solve(explicit)
    assert a.diagnostics['solver_mu_strategy'] == b.diagnostics['solver_mu_strategy'] == 'monotone'
    np.testing.assert_array_equal(a.states, b.states)
    np.testing.assert_array_equal(a.action, b.action)
    np.testing.assert_array_equal(a.diagnostics['prediction_inputs'], b.diagnostics['prediction_inputs'])


def test_adaptive_keeps_current_feedback_hard_constraints_and_failure_boundary():
    c = controller()
    result = solve(c)
    assert result.diagnostics['accepted']
    assert result.diagnostics['solver_mu_strategy'] == 'adaptive'
    assert result.diagnostics['max_constraint_residual'] <= c.tolerance
    np.testing.assert_allclose(result.states[9:, 0], [.1, -.05, .3, .27], atol=1e-10)
    u = np.asarray(result.diagnostics['prediction_inputs'])
    np.testing.assert_allclose(np.diff(result.states[12]), .1*u[3], atol=1e-8)
    np.testing.assert_array_equal(result.action, u[:, 0])
    assert np.max(np.abs(u[:3])) <= 6.+c.tolerance
    assert np.max(np.abs(u[3])) <= 2.+c.tolerance
    assert result.states[2, 1:].min() >= 2.-c.tolerance
    assert np.max(np.linalg.norm(result.states[3:6, 1:], axis=0)) <= 15.+c.tolerance
    assert np.max(np.abs(result.states[7:9, 1:])) <= np.deg2rad(35.)+c.tolerance
    previous, last_action = deepcopy(c.previous), c.last_action.copy()
    previous_outer = c.previous_outer.copy()
    with pytest.raises(SolveFailure):
        solve(c, altitude=-100.)
    np.testing.assert_array_equal(c.last_action, last_action)
    np.testing.assert_array_equal(c.previous_outer, previous_outer)
    for actual, expected in zip(c.previous, previous):
        np.testing.assert_array_equal(actual, expected)
