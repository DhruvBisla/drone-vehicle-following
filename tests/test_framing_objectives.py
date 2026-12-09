"""Independent geometry, objective, and matched-study regression checks."""
from copy import deepcopy
import json
from pathlib import Path
import runpy

import casadi as ca
import numpy as np
import pytest

from drone_following.controller import SolveFailure
from drone_following.framing import (camera_mount, ellipsoid_area, reference_areas,
                                     relative_position, validate_region)
from drone_following.framing_metrics import evaluate_framing
from drone_following.scenarios import car_trajectory
from drone_following.state import CarState, DroneState
from drone_following.tracking_mpc import TrackingMPCController, following_references

ROOT = Path(__file__).resolve().parents[1]
RUNNER = runpy.run_path(str(ROOT/'scripts/run_tracking_experiment.py'))


def _config():
    return json.loads((ROOT/'configs/framing_objectives.json').read_text())


def _controller(objective='region', area_weight=0., horizon=4, **overrides):
    cfg = _config()
    settings = dict(cfg['tracking_mpc'], **cfg['framing_mpc'])
    settings['weights'] = dict(settings['weights'], image_area=area_weight)
    settings.update(visibility_target='box', following_objective=objective)
    settings.update(overrides)
    return TrackingMPCController(horizon=horizon, **settings)


def _straight_prediction(n=4):
    return tuple(CarState(k*.1, [.4*k, 0., 0.], [4., 0., 0.], 0.) for k in range(n+1))


def test_physical_ellipsoid_area_matches_closed_form_and_inverse_square_scaling():
    # For SPD D, det(J D J.T) = det(D) * q.T inv(D) q / Z**6.
    # This independent closed form does not compute the implementation's minors.
    rng = np.random.default_rng(19)
    orientation, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    if np.linalg.det(orientation) < 0:
        orientation[:, 0] *= -1
    shape = orientation @ np.diag([4., .81, .5625]) @ orientation.T
    q = np.array([1.2, -.7, 8.])
    expected = np.pi*np.sqrt(np.linalg.det(shape)*(q @ np.linalg.solve(shape, q)))/q[2]**3
    actual = float(ellipsoid_area(ca.DM(q), ca.DM(orientation), guarded=False))
    assert actual == pytest.approx(expected, rel=1e-12)
    farther = float(ellipsoid_area(ca.DM(2*q), ca.DM(orientation), guarded=False))
    assert farther == pytest.approx(actual/4., rel=1e-12)


def test_guarded_area_and_first_two_derivatives_are_finite_across_camera_plane():
    q = ca.MX.sym('center', 3)
    area = ellipsoid_area(q, ca.DM(camera_mount(np.deg2rad(25.)).T))
    function = ca.Function('guarded_area_derivatives', [q],
                           [area, ca.gradient(area, q), ca.hessian(area, q)[0]])
    for z in (-20., -1., -1e-9, 0., 1e-9, 1., 20.):
        outputs = function([.3, -.2, z])
        assert float(outputs[0]) > 0
        assert all(np.all(np.isfinite(np.asarray(value))) for value in outputs)


def test_reference_area_and_vehicle_center_geometry_have_independent_values():
    distance = 12./np.cos(np.deg2rad(25.))
    references = reference_areas(distance, 25.)
    assert references['physical'] == pytest.approx(.017493216599137718, rel=1e-12)
    assert 0 < references['surrogate'] < references['physical']
    reference_surrogate = float(ellipsoid_area(ca.DM([0., 0., distance]),
                                               ca.DM(camera_mount(np.deg2rad(25.)).T)))
    assert reference_surrogate/references['surrogate']-1. == pytest.approx(0., abs=1e-15)
    prediction = _straight_prediction()
    positions, velocities = following_references(prediction, distance, 25., .75)
    np.testing.assert_allclose(positions[0], [-12., 0., 6.345691897859984], atol=1e-12)
    np.testing.assert_allclose(velocities, np.tile([4., 0., 0.], (5, 1)), atol=1e-12)
    np.testing.assert_array_equal(prediction[0].position, [0., 0., 0.])
    # A quarter turn maps world (-2, -12, 6.75) about ground (-2, 0, 1)
    # into local (-12, 0, 5), using a center at ground + .75 m exactly once.
    relative = relative_position(ca.DM([-2., -12., 6.75]), ca.DM([-2., 0., 1.]), np.pi/2, .75)
    np.testing.assert_allclose(np.asarray(relative).ravel(), [-12., 0., 5.], atol=1e-12)


@pytest.mark.parametrize('bad_bounds', [
    {'preferred_min': [-15., -4., 5.]},
    dict(preferred_min=[-15., -4., 5.], preferred_max=[-6., 4., 10.], outer_min=[-15., -12., 3.], outer_max=[-3., 12., 15.]),
    dict(preferred_min=[-15., -4., 5.], preferred_max=[-6., 4., 10.], outer_min=[-25., -12., np.nan], outer_max=[-3., 12., 15.]),
])
def test_invalid_or_non_nested_region_is_rejected(bad_bounds):
    with pytest.raises(ValueError):
        validate_region(bad_bounds)


def test_region_position_objective_is_zero_inside_and_matches_scaled_box_distance():
    # Remove all other terms to inspect the actual built positional objective.
    weights = dict(position=4., velocity=0., image=0., image_motion=0.,
                   acceleration=0., yaw_rate=0., input_change=0., terminal=3.,
                   slack=0., image_area=0.)
    controller = _controller(horizon=2, weights=weights)
    cost = ca.Function('region_only_cost', [controller.region_slack], [controller.opti.f])
    bounds = controller.region
    points = [np.array([-12., 0., 7.]), np.array([-5., -5., 4.])]
    epsilon = np.column_stack([np.r_[np.maximum(r-bounds['preferred_max'], 0.),
                                     np.maximum(bounds['preferred_min']-r, 0.)] for r in points])
    assert float(cost(np.zeros((6, 2)))) == 0.
    np.testing.assert_array_equal(epsilon[:, 0], np.zeros(6))
    # Second sample violates x, y, z by 1 m each: 4*(.5²+.5²+1²),
    # with the same terminal multiplier 3 used by fixed-reference tracking.
    assert float(cost(epsilon)) == pytest.approx(18., abs=1e-12)


def test_accepted_region_solution_respects_rotated_outer_box_and_six_slack_faces():
    n = 6
    prediction = tuple(CarState(k*.1, [.4*k, .004*k*k, 0.], [4., .08*k, 0.], .02*k)
                       for k in range(n+1))
    controller = _controller(area_weight=1., horizon=n)
    result = controller.solve(DroneState([-9., -1.5, 4.], [4., 0., 0.], .05), prediction)
    assert result.diagnostics['accepted']
    epsilon = controller.previous_region
    assert epsilon.shape == (6, n)
    assert np.min(epsilon) >= -1e-4
    corners = np.asarray(controller.opti.value(controller.corners)).T.reshape(n+1, 8, 3)
    np.testing.assert_allclose(corners[:, :, 2].min(axis=1), 0., atol=1e-12)
    np.testing.assert_allclose(corners[:, :, 2].max(axis=1), 1.5, atol=1e-12)
    for k, target in enumerate(prediction[1:]):
        delta = result.states[:3, k+1]-target.position-[0., 0., .75]
        c, s = np.cos(target.yaw), np.sin(target.yaw)
        relative = np.array([c*delta[0]+s*delta[1], -s*delta[0]+c*delta[1], delta[2]])
        assert np.all(relative >= controller.region['outer_min']-1e-4)
        assert np.all(relative <= controller.region['outer_max']+1e-4)
        assert np.all(relative <= controller.region['preferred_max']+epsilon[:3, k]+1e-4)
        assert np.all(relative >= controller.region['preferred_min']-epsilon[3:, k]-1e-4)
        yaw, roll, pitch = result.states[6:9, k+1]
        cy, sy, cr, sr, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
        rz = np.array([[cy, -sy, 0.], [sy, cy, 0.], [0., 0., 1.]])
        ry = np.array([[cp, 0., sp], [0., 1., 0.], [-sp, 0., cp]])
        rx = np.array([[1., 0., 0.], [0., cr, -sr], [0., sr, cr]])
        body_center = (rz @ ry @ rx).T @ (-delta)
        tilt = np.deg2rad(25.)
        center_depth = np.cos(tilt)*body_center[0]-np.sin(tilt)*body_center[2]
        assert center_depth >= 1.-1e-4
    assert result.diagnostics['prediction_region_slack_max_m'] == pytest.approx(epsilon.max())


@pytest.mark.parametrize('objective, area_weight', [('fixed', 0.), ('region', 0.), ('region', 1.)])
def test_nominal_straight_following_needs_nearly_zero_commands(objective, area_weight):
    controller = _controller(objective, area_weight)
    prediction = _straight_prediction()
    initial = DroneState([-12., 0., 6.345691897859984], [4., 0., 0.], 0.)
    result = controller.solve(initial, prediction)
    np.testing.assert_allclose(result.action, np.zeros(4), atol=1e-5, rtol=0.)
    assert result.diagnostics['max_constraint_residual'] < 1e-4


def test_failed_region_solve_preserves_last_accepted_action_and_warm_start():
    controller = _controller(area_weight=1.)
    prediction = _straight_prediction()
    controller.solve(DroneState([-12., 0., 6.345691897859984], [4., 0., 0.], 0.), prediction)
    last_action = controller.last_action.copy()
    previous = tuple(a.copy() for a in controller.previous)
    region = controller.previous_region.copy()
    with pytest.raises(SolveFailure):
        controller.solve(DroneState([100., 0., -100.], [0., 0., 0.], 0.), prediction)
    np.testing.assert_array_equal(controller.last_action, last_action)
    np.testing.assert_array_equal(controller.previous_region, region)
    for actual, expected in zip(controller.previous, previous):
        np.testing.assert_array_equal(actual, expected)


def test_physical_framing_metrics_use_center_and_preserve_ground_arrays():
    cfg = _config()
    distance = cfg['mpc']['d_ref']
    height = 12.*np.tan(np.deg2rad(25.))
    yaw = np.array([0., np.pi/2])
    car = np.array([[1., 2., 0., 0., 0., 0., yaw[0]],
                    [3., 4., 1., 0., 0., 0., yaw[1]]])
    drone = car.copy()
    drone[:, :3] += np.column_stack([-12*np.cos(yaw), -12*np.sin(yaw), np.full(2, .75+height)])
    quaternion = np.column_stack([np.cos(yaw/2), np.zeros((2, 2)), np.sin(yaw/2)])
    arrays = {'car': car.copy(), 'drone': drone, 'quaternion_wxyz': quaternion,
              'image_uv': np.full((2, 2), .123), 'optical_depth': np.full(2, 42.)}
    metrics = evaluate_framing(arrays, cfg)
    np.testing.assert_allclose(arrays['framing_relative_position'], np.tile([-12., 0., height], (2, 1)), atol=1e-12)
    np.testing.assert_allclose(arrays['framing_center_uv'], 0., atol=1e-12)
    np.testing.assert_allclose(arrays['framing_center_depth'], distance, atol=1e-12)
    np.testing.assert_allclose(arrays['framing_ellipsoid_area'], .017493216599137718, atol=1e-12)
    assert metrics['framing_center_standoff_rmse_m'] < 1e-12
    assert metrics['framing_area_relative_error_rms_valid_only'] < 1e-12
    assert metrics['framing_preferred_region_outside_fraction'] == 0.
    assert metrics['framing_area_valid_fraction'] == 1.
    np.testing.assert_array_equal(arrays['car'], car)
    np.testing.assert_array_equal(arrays['image_uv'], np.full((2, 2), .123))
    np.testing.assert_array_equal(arrays['optical_depth'], np.full(2, 42.))


def test_area_metrics_reject_ellipsoid_crossing_camera_plane_even_if_center_is_positive():
    cfg = _config()
    tilt = np.deg2rad(25.)
    ground = .5*np.array([np.cos(tilt), 0., -np.sin(tilt)])-[0., 0., .75]
    arrays = {'drone': np.zeros((1, 7)), 'car': np.r_[ground, np.zeros(4)][None, :],
              'quaternion_wxyz': np.array([[1., 0., 0., 0.]])}
    metrics = evaluate_framing(arrays, cfg)
    assert arrays['framing_center_depth'][0] == pytest.approx(.5)
    assert metrics['framing_area_valid_fraction'] == 0.
    assert metrics['framing_area_relative_error_rms_valid_only'] is None
    assert np.isnan(arrays['framing_ellipsoid_area'][0])


def test_runner_config_rejects_mixed_study_and_hidden_area_weight_changes():
    cfg = _config()
    RUNNER['validate_config'](cfg)
    mixed = deepcopy(cfg)
    mixed['controllers'].append('camera_tracking')
    with pytest.raises(ValueError, match='separate'):
        RUNNER['validate_config'](mixed)
    override = deepcopy(cfg)
    override['tracking_mpc']['weights']['image_area'] = 2.
    with pytest.raises(ValueError, match='image_area weight'):
        RUNNER['validate_config'](override)
    misplaced = deepcopy(cfg)
    misplaced['tracking_mpc']['target_height_m'] = .75
    with pytest.raises(ValueError, match='belong in framing_mpc'):
        RUNNER['validate_config'](misplaced)


@pytest.mark.parametrize('name, objective, area_weight', [
    ('framing_fixed', 'fixed', 0.), ('framing_region', 'region', 0.), ('framing_region_area', 'region', 1.)])
def test_runner_selects_only_intended_candidate_changes_and_does_not_mutate_config(name, objective, area_weight):
    cfg = _config()
    cfg.update(horizon=4, duration_s=.1, controllers=[name])
    original = deepcopy(cfg)
    car = car_trajectory(6, .1, 'team_route')
    metrics, logs, arrays = RUNNER['run'](name, 'mujoco_rigid_body', 'current_state_cv', cfg, car)
    assert cfg == original
    assert metrics['completed'] and logs[0]['solver']['accepted']
    assert logs[0]['solver']['following_objective'] == objective
    assert logs[0]['solver']['image_area_weight'] == area_weight
    assert logs[0]['solver']['visibility_target'] == 'box'
    assert (logs[0]['solver']['prediction_region_slack_max_m'] is None) == (objective == 'fixed')
    np.testing.assert_array_equal(arrays['car'][:, 2], np.zeros(2))
    assert not np.allclose(arrays['image_uv'], arrays['framing_center_uv'])


def test_legacy_configuration_and_default_controller_remain_ground_reference_only():
    cfg = json.loads((ROOT/'configs/tracking_experiment.json').read_text())
    RUNNER['validate_config'](cfg)
    assert cfg['mpc']['d_ref'] == 8.
    assert 'framing_mpc' not in cfg
    assert cfg['controllers'] == ['team_baseline', 'camera_tracking_no_attitude', 'camera_tracking']
    legacy = TrackingMPCController(horizon=4)
    assert legacy.target_height_m == 0.
    assert legacy.region is None and legacy.region_slack is None
    assert legacy.weights['image_area'] == 0.
    cfg.update(horizon=4, duration_s=.1, controllers=['camera_tracking'])
    metrics, _, arrays = RUNNER['run']('camera_tracking', 'mujoco_rigid_body', 'current_state_cv',
                                      cfg, car_trajectory(6, .1, 'team_route'))
    assert not any(key.startswith('framing_') for key in metrics)
    assert not any(key.startswith('framing_') for key in arrays)
