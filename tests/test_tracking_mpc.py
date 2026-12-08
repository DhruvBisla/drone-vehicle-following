import casadi as ca
import numpy as np
import pytest

from drone_following.controller import SolveFailure
from drone_following.mujoco_plant import MuJoCoPlant, _desired_rotation
from drone_following.state import CarState, DroneState
from drone_following.tracking_mpc import TrackingMPCController, following_references, optical_coordinates, lag_step, rotation_rpy
from drone_following.v2v import transmit_current_state, predict_constant_velocity


def test_following_reference_centers_level_camera_and_turn_velocity():
    dt = .1
    prediction = tuple(CarState(k*dt, [0, 0, 0], [0, 0, 0], k*.03) for k in range(4))
    p, v = following_references(prediction, 8., 25.)
    for i, state in enumerate(prediction):
        x = np.r_[p[i], [0, 0, 0], state.yaw, 0, 0]
        optical = np.asarray(optical_coordinates(ca.DM(x), ca.DM(state.position), np.deg2rad(25.))).ravel()
        np.testing.assert_allclose(optical, [0, 0, 8.], atol=1e-10)
    assert np.linalg.norm(v[1]) > 2. # moving offset despite stationary car reference


def test_lag_model_does_not_instantly_apply_horizontal_acceleration():
    x = ca.DM([0, 0, 4, 0, 0, 0, 0, 0, 0])
    next_x = np.asarray(lag_step(x, ca.DM([1., 0, 0, 0]), .1, .18)).ravel()
    assert 0 < next_x[3] < .1
    assert 0 < next_x[8] < np.arctan(1/9.81)
    np.testing.assert_allclose(np.asarray(lag_step(x, ca.DM.zeros(4), .1, .18)).ravel(), np.asarray(x).ravel(), atol=1e-9)


@pytest.mark.parametrize('yaw', [0., .5, -2.])
def test_mixed_axis_steady_tilt_has_correct_force_and_yaw(yaw):
    acceleration = np.array([4., 4., 0.])
    force = acceleration+[0., 0., 9.81]
    rotation = _desired_rotation(force, yaw)
    np.testing.assert_allclose(rotation[:, 2], force/np.linalg.norm(force), atol=1e-12)
    assert np.arctan2(rotation[1, 0], rotation[0, 0]) == pytest.approx(yaw)
    rpy = [np.arctan2(rotation[2, 1], rotation[2, 2]), np.arcsin(-rotation[2, 0]), yaw]
    np.testing.assert_allclose(np.asarray(rotation_rpy(*rpy)), rotation, atol=1e-12)
    state = np.r_[[0., 0., 4., 0., 0., 0., yaw], rpy[:2]]
    next_x = np.asarray(lag_step(ca.DM(state), ca.DM(np.r_[acceleration, 0.]), .1, .18)).ravel()
    np.testing.assert_allclose(next_x[3:6], .1*acceleration, atol=1e-10)


def test_full_camera_projection_matches_mujoco_at_nonzero_attitude():
    plant = MuJoCoPlant(DroneState([0, 0, 4], [0, 0, 0], .3), .1)
    for _ in range(4): plant.step([1.5, 1., 0.], .1)
    drone = plant.state(); rpy = plant.diagnostics()['euler_rpy_rad']
    x = ca.DM(np.r_[drone.position, drone.velocity, drone.yaw, rpy[:2]])
    point = np.array([10., 1., 0.])
    uv, depth = plant.camera_coordinates(point)
    xyz = np.asarray(optical_coordinates(x, ca.DM(point), np.deg2rad(25.))).ravel()
    np.testing.assert_allclose(xyz[:2]/xyz[2], uv, atol=1e-10)
    assert xyz[2] == pytest.approx(depth)


def test_stationary_reference_has_zero_control_and_small_residual():
    prediction = predict_constant_velocity(transmit_current_state(CarState(0., [0, 0, 0], [0, 0, 0], 0)), 4, .1)
    p, _ = following_references(prediction, 8., 25.)
    controller = TrackingMPCController(horizon=4)
    result = controller.solve(DroneState(p[0], [0, 0, 0], 0), prediction)
    assert result.diagnostics['accepted']
    assert result.diagnostics['max_constraint_residual'] < 1e-4
    np.testing.assert_allclose(result.action, np.zeros(4), atol=1e-3)


def test_failed_tracking_solve_returns_no_action():
    prediction = predict_constant_velocity(transmit_current_state(CarState(0., [10, 0, 0], [0, 0, 0], 0)), 2, .1)
    controller = TrackingMPCController(horizon=2)
    with pytest.raises(SolveFailure): controller.solve(DroneState([0, 0, -100], [0, 0, 0], 0), prediction)
    assert controller.previous is None
    np.testing.assert_array_equal(controller.last_action, np.zeros(4))
