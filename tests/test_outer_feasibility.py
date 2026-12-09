"""Outer-region relaxation must be explicit and leave physical limits hard."""
from copy import deepcopy

import casadi as ca
import numpy as np
import pytest

from drone_following.controller import SolveFailure
from drone_following.framing import validate_braking_guard, vertical_braking_margin
from drone_following.state import DroneState
from test_framing_objectives import _config, _controller, _straight_prediction, RUNNER


@pytest.mark.parametrize('options', [
    {'outer_constraint_mode': 'expand'},
    {'outer_constraint_mode': 'soft', 'following_region': None},
    {'outer_slack_weight': 0.}, {'outer_slack_weight': np.nan},
])
def test_invalid_outer_policy_rejected(options):
    with pytest.raises(ValueError):
        _controller(objective='fixed', **options)


def test_outer_penalty_is_six_face_l1_l2_with_one_meter_scale():
    weights = dict.fromkeys(_config()['tracking_mpc']['weights'], 0.)
    controller = _controller(horizon=2, weights=weights, outer_constraint_mode='soft', outer_slack_weight=17.)
    cost = ca.Function('outer_penalty', [controller.outer_slack], [controller.opti.f])
    epsilon = np.zeros((6, 2))
    epsilon[0, 0] = .2
    epsilon[5, 1] = .4
    assert float(cost(epsilon)) == pytest.approx(17*(.2+.4+.2**2+.4**2))


def test_soft_outer_accepts_recoverable_boundary_crossing_and_keeps_physical_bounds():
    # In 0.1 s a level quad cannot move 0.5 m behind the front face.
    # Soft mode may admit the positional violation without increasing authority.
    prediction = _straight_prediction()
    initial = DroneState([-2.5, 0., 6.345691897859984], [4., 0., 0.], 0.)
    with pytest.raises(SolveFailure):
        _controller().solve(initial, prediction)
    controller = _controller(outer_constraint_mode='soft')
    result = controller.solve(initial, prediction)
    epsilon = np.array(result.diagnostics['prediction_outer_slack_faces_m'])
    relative = result.states[:3, 1:]-np.array([s.position for s in prediction[1:]]).T-[[0.], [0.], [.75]]
    bounds = controller.region
    violations = np.vstack([relative-np.array(bounds['outer_max'])[:, None],
                            np.array(bounds['outer_min'])[:, None]-relative])
    assert epsilon.shape == (6, 4) and epsilon.min() >= -1e-4
    assert epsilon.max() > .4
    assert np.max(violations-epsilon) < 1e-4
    assert result.diagnostics['prediction_outer_slack_max_m'] == pytest.approx(epsilon.max())
    assert result.diagnostics['outer_constraint_mode'] == 'soft'
    assert np.min(result.states[2, 1:]) >= 2.-1e-4
    assert np.max(np.linalg.norm(result.states[3:6, 1:], axis=0)) <= 15.+1e-4
    assert np.abs(controller.previous[1][:3]).max() <= 6.+1e-4
    assert np.abs(controller.previous[1][3]).max() <= 2.+1e-4
    before_action = controller.last_action.copy()
    before_outer = controller.previous_outer.copy()
    with pytest.raises(SolveFailure):
        controller.solve(DroneState([-12., 0., -100.], [4., 0., 0.], 0.), prediction)
    np.testing.assert_array_equal(controller.last_action, before_action)
    np.testing.assert_array_equal(controller.previous_outer, before_outer)


def test_runner_outer_policy_is_explicit_and_validated():
    cfg = _config()
    RUNNER['validate_config'](cfg)
    assert 'outer_constraint_mode' not in cfg['framing_mpc']
    soft = deepcopy(cfg)
    soft['framing_mpc'].update(outer_constraint_mode='soft', outer_slack_weight=1000.)
    RUNNER['validate_config'](soft)
    for key, value in [('outer_constraint_mode', 'off'), ('outer_slack_weight', -1.)]:
        bad = deepcopy(soft)
        bad['framing_mpc'][key] = value
        with pytest.raises(ValueError):
            RUNNER['validate_config'](bad)
    bad = deepcopy(soft)
    bad['tracking_mpc']['outer_constraint_mode'] = 'soft'
    with pytest.raises(ValueError, match='belong'):
        RUNNER['validate_config'](bad)


GUARD = {'deceleration_mps2': 3., 'altitude_buffer_m': .5}


@pytest.mark.parametrize('settings', [{}, {'deceleration_mps2': 0., 'altitude_buffer_m': .5},
                                    {'deceleration_mps2': 7., 'altitude_buffer_m': .5},
                                    {'deceleration_mps2': 3., 'altitude_buffer_m': -1.},
                                    {'deceleration_mps2': np.inf, 'altitude_buffer_m': .5}])
def test_invalid_braking_guard_rejected(settings):
    with pytest.raises(ValueError):
        validate_braking_guard(settings)


def test_vertical_braking_reserve_boundary_smoothness_and_failed_state():
    v = ca.MX.sym('v')
    margin = vertical_braking_margin(4., v, GUARD)
    f = ca.Function('braking_derivatives', [v], [margin, ca.gradient(margin, v), ca.hessian(margin, v)[0]])
    for velocity in (-4., -.01, 0., .01, 4.):
        outputs = f(velocity)
        assert all(np.all(np.isfinite(np.asarray(x))) for x in outputs)
        down = (np.hypot(velocity, .01)-velocity)/2
        boundary = 2.5+down**2/6.
        assert float(vertical_braking_margin(boundary, velocity, GUARD)) == pytest.approx(0., abs=1e-14)
        # Smoothed guard contains at least the unsmoothed stopping reserve.
        assert boundary >= 2.5+max(-velocity, 0.)**2/6.
    assert float(vertical_braking_margin(2.895981129283134, -3.3624936474861356, GUARD)) < -1.48


def test_braking_guard_is_world_frame_and_covers_terminal_prediction():
    controller = _controller(horizon=8, outer_constraint_mode='soft', vertical_braking_guard=GUARD)
    result = controller.solve(DroneState([-12., 0., 4.5], [4., 0., -2.], 0.), _straight_prediction(8))
    z, vz = result.states[2, 1:], result.states[5, 1:]
    independent = z-2.5-((np.hypot(vz, .01)-vz)/2.)**2/6.
    assert len(independent) == 8 and independent.min() >= -1e-4
    assert result.diagnostics['prediction_min_vertical_braking_margin_m'] == pytest.approx(independent.min())
    assert result.diagnostics['vertical_braking_guard'] == GUARD
    previous = tuple(x.copy() for x in controller.previous)
    outer = controller.previous_outer.copy()
    action = controller.last_action.copy()
    with pytest.raises(SolveFailure):
        controller.solve(DroneState([-12., 0., 2.6], [4., 0., -6.], 0.), _straight_prediction(8))
    for actual, expected in zip(controller.previous, previous):
        np.testing.assert_array_equal(actual, expected)
    np.testing.assert_array_equal(controller.previous_outer, outer)
    np.testing.assert_array_equal(controller.last_action, action)


def test_default_controller_has_no_braking_constraint_or_metrics():
    controller = _controller(outer_constraint_mode='soft')
    result = controller.solve(DroneState([-12., 0., 6.345691897859984], [4., 0., 0.], 0.), _straight_prediction())
    assert controller.vertical_braking_guard is None
    assert result.diagnostics['prediction_min_vertical_braking_margin_m'] is None
    assert result.diagnostics['vertical_braking_guard'] is None


def test_soft_reserve_cost_and_stage_slacks_preserve_physical_floor():
    weights = dict.fromkeys(_config()['tracking_mpc']['weights'], 0.)
    pure = _controller(horizon=2, weights=weights, vertical_braking_guard=GUARD,
                       braking_constraint_mode='soft', braking_slack_weight=13.)
    cost = ca.Function('reserve_only_cost', [pure.braking_slack], [pure.opti.f])
    assert float(cost(np.array([[.2, .5]]))) == pytest.approx(13*(.2+.5+.2**2+.5**2))
    initial = DroneState([-12., 0., 4.85762171], [4., 0., -4.21476075], 0.)
    prediction = _straight_prediction()
    with pytest.raises(SolveFailure):
        _controller(vertical_braking_guard=GUARD, outer_constraint_mode='soft').solve(initial, prediction)
    controller = _controller(vertical_braking_guard=GUARD, braking_constraint_mode='soft', outer_constraint_mode='soft')
    result = controller.solve(initial, prediction)
    slack = np.array(result.diagnostics['prediction_vertical_braking_slack_m'])
    z, vz = result.states[2, 1:], result.states[5, 1:]
    margin = z-2.5-((np.hypot(vz, .01)-vz)/2.)**2/6.
    assert slack.shape == (4,) and slack.min() >= -1e-4 and slack.max() > .1
    assert margin.min() < 0 and np.min(margin+slack) >= -1e-4
    assert z.min() >= 2.-1e-4
    assert result.diagnostics['prediction_min_vertical_braking_margin_m'] == pytest.approx(margin.min())
    assert result.diagnostics['prediction_vertical_braking_slack_max_m'] == pytest.approx(slack.max())
    previous_braking = controller.previous_braking.copy()
    previous_action = controller.last_action.copy()
    with pytest.raises(SolveFailure):
        controller.solve(DroneState([-12., 0., -100.], [4., 0., 0.], 0.), prediction)
    np.testing.assert_array_equal(controller.previous_braking, previous_braking)
    np.testing.assert_array_equal(controller.last_action, previous_action)


@pytest.mark.parametrize('options', [{'braking_constraint_mode': 'off'},
                                    {'braking_constraint_mode': 'soft'},
                                    {'braking_slack_weight': 0.},
                                    {'braking_slack_weight': np.inf}])
def test_invalid_soft_reserve_configuration_rejected(options):
    with pytest.raises(ValueError):
        _controller(**options)
