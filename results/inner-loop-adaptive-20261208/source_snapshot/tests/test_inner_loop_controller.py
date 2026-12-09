"""Current-state feedback and accepted-only integration for the 13-state MPC."""
from copy import deepcopy
import json
from pathlib import Path
import runpy

import numpy as np
import pytest

from drone_following.controller import SolveFailure
from drone_following.state import CarState, DroneState
from drone_following.tracking_mpc import TrackingMPCController
from drone_following.scenarios import car_trajectory

ROOT = Path(__file__).resolve().parents[1]
RUNNER = runpy.run_path(str(ROOT/'scripts/run_tracking_experiment.py'))


def config():
    return json.loads((ROOT/'configs/framing_inner_loop.json').read_text())


def controller():
    cfg = config()
    return TrackingMPCController(horizon=3, **cfg['tracking_mpc'], **cfg['framing_mpc'],
                                 visibility_target='box', following_objective='region')


def prediction():
    return tuple(CarState(k*.1, [.4*k, 0., 0.], [4., 0., 0.], 0.) for k in range(4))


def test_inner_loop_requires_current_internal_feedback_and_preserves_failed_warm_start():
    c = controller()
    initial = DroneState([-12., 0., 6.345691897859984], [4., 0., 0.], 0.)
    with pytest.raises(ValueError, match='current body angular velocity'):
        c.solve(initial, prediction())
    with pytest.raises(ValueError):
        c.solve(initial, prediction(), body_angular_velocity=[0., 0.], yaw_reference=0.)
    result = c.solve(initial, prediction(), body_angular_velocity=[.05, -.04, .1], yaw_reference=.08)
    assert result.states.shape == (13, 4)
    np.testing.assert_allclose(result.states[9:, 0], [.05, -.04, .1, .08], atol=1e-10)
    inputs = np.array(result.diagnostics['prediction_inputs'])
    np.testing.assert_allclose(np.diff(result.states[12]), .1*inputs[3], atol=1e-8)
    previous = tuple(x.copy() for x in c.previous)
    last_action = c.last_action.copy()
    with pytest.raises(SolveFailure):
        c.solve(DroneState([-12., 0., -100.], [4., 0., 0.], 0.), prediction(),
                body_angular_velocity=[0., 0., 0.], yaw_reference=0.)
    np.testing.assert_array_equal(c.last_action, last_action)
    for actual, expected in zip(c.previous, previous):
        np.testing.assert_array_equal(actual, expected)


def test_runner_initializes_from_current_sample_and_saves_future_controls():
    cfg = config()
    cfg.update(horizon=3, duration_s=.2, controllers=['framing_region'])
    original = deepcopy(cfg)
    RUNNER['validate_config'](cfg)
    metrics, logs, arrays = RUNNER['run']('framing_region', 'mujoco_rigid_body', 'current_state_cv',
                                        cfg, car_trajectory(6, .1, 'team_route'))
    assert cfg == original and metrics['completed']
    assert arrays['drone_predictions'].shape == (2, 13, 4)
    assert arrays['control_predictions'].shape == (2, 4, 3)
    np.testing.assert_allclose(arrays['drone_predictions'][:, 9:12, 0], arrays['angular_velocity_body_rad_s'][:-1], atol=1e-10)
    np.testing.assert_allclose(arrays['drone_predictions'][:, 12, 0], arrays['yaw_reference_rad'][:-1], atol=1e-10)
    np.testing.assert_allclose(arrays['control_predictions'][:, :, 0], arrays['inputs'], atol=0., rtol=0.)
    np.testing.assert_allclose(np.diff(arrays['yaw_reference_rad']), .1*arrays['inputs'][:, 3], atol=1e-10)
    for k, row in enumerate(logs):
        np.testing.assert_allclose(arrays['angular_velocity_body_rad_s'][k+1], row['plant']['angular_velocity_body_rad_s'], atol=0.)
        assert row['solver']['prediction_model'] == 'inner_loop'
        assert row['solver']['prediction_state_dim'] == 13


def test_runner_rejects_inner_loop_without_supported_feedback_source():
    cfg = config()
    cfg['plants'] = ['double_integrator']
    with pytest.raises(ValueError, match='feedback requires'):
        RUNNER['validate_config'](cfg)
