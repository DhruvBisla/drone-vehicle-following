"""Outer-region relaxation must be explicit and leave physical limits hard."""
from copy import deepcopy

import casadi as ca
import numpy as np
import pytest

from drone_following.controller import SolveFailure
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
