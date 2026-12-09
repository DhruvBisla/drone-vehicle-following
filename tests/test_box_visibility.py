"""Independent geometry and accepted-solution checks for whole-car visibility."""

import casadi as ca
import numpy as np
import pytest

from drone_following.mujoco_plant import MuJoCoPlant
from drone_following.state import CarState, DroneState
from drone_following.target_geometry import car_box_corners
from drone_following.tracking_mpc import TrackingMPCController, optical_coordinates


def _optical_numpy(state, points, tilt_deg=25.):
    """Compose elementary frame rotations, independently of the CasADi helper."""
    yaw, roll, pitch = state[6:9]
    cy, sy = np.cos(yaw), np.sin(yaw)
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    a = np.deg2rad(tilt_deg)
    body_from_optical = np.column_stack([
        [0., -1., 0.], [-np.sin(a), 0., -np.cos(a)],
        [np.cos(a), 0., -np.sin(a)]])
    return (np.asarray(points)-state[:3]) @ (rz @ ry @ rx @ body_from_optical)


def test_quarter_turn_preserves_box_dimensions_and_ground_anchor():
    anchor = np.array([3., -4., 2.])
    corners = car_box_corners(anchor, np.pi/2)
    expected = np.array([[x, y, z]
                         for x in (2.1, 3.9)
                         for y in (-6., -2.)
                         for z in (2., 3.5)])
    # Compare sets: the helper's ordering is not part of the geometry contract.
    distances = np.linalg.norm(corners[:, None, :]-expected[None, :, :], axis=2)
    np.testing.assert_allclose(distances.min(axis=0), 0., atol=1e-12)
    np.testing.assert_allclose(corners.mean(axis=0), anchor+[0., 0., .75], atol=1e-12)
    np.testing.assert_allclose(np.ptp(corners, axis=0), [1.8, 4., 1.5], atol=1e-12)


def test_all_rotated_corners_project_like_mujoco_at_nonzero_attitude():
    plant = MuJoCoPlant(DroneState([0., 0., 4.], [0., 0., 0.], .3), .1)
    for _ in range(4):
        plant.step([1.5, 1., 0.], .1)
    drone = plant.state()
    roll, pitch, _ = plant.diagnostics()['euler_rpy_rad']
    assert abs(roll) > .01 and abs(pitch) > .01
    state = np.r_[drone.position, drone.velocity, drone.yaw, roll, pitch]
    corners = car_box_corners([10., 1., 0.], .7)
    independent = _optical_numpy(state, corners)
    for corner, expected in zip(corners, independent):
        uv, depth = plant.camera_coordinates(corner)
        symbolic = np.asarray(optical_coordinates(ca.DM(state), ca.DM(corner), np.deg2rad(25.))).ravel()
        np.testing.assert_allclose(symbolic, expected, atol=1e-10)
        np.testing.assert_allclose(expected[:2]/expected[2], uv, atol=1e-10)
        assert expected[2] == pytest.approx(depth, abs=1e-10)


def test_centered_ground_point_can_be_visible_while_car_is_clipped():
    tilt = np.deg2rad(25.)
    state = np.array([-4*np.cos(tilt), 0., 4*np.sin(tilt), 0., 0., 0., 0., 0., 0.])
    point = _optical_numpy(state, [[0., 0., 0.]])[0]
    np.testing.assert_allclose(point, [0., 0., 4.], atol=1e-12)
    corners = _optical_numpy(state, car_box_corners([0., 0., 0.], 0.))
    assert np.all(corners[:, 2] > 0.)
    limits = np.tan(np.deg2rad([35., 22.5]))
    assert np.any(np.abs(corners[:, :2]/corners[:, 2, None]) > limits)


@pytest.mark.parametrize('initial_position', [[-9., -1.5, 4.], [-4., 0., 2.]])
def test_accepted_box_solution_satisfies_every_corner_with_recorded_slacks(initial_position):
    n, dt = 6, .1
    prediction = tuple(CarState(k*dt, [.4*k, .01*k*k, 0.], [4., .2*k, 0.], .06*k)
                       for k in range(n+1))
    controller = TrackingMPCController(horizon=n, visibility_target='box')
    solution = controller.solve(DroneState(initial_position, [4., 0., 0.], .05), prediction)
    assert solution.diagnostics['accepted']
    states, _, slacks = controller.previous
    assert slacks.shape == (3, n)  # One shared sf and sz per stage, not per corner.
    half_fov = np.tan(np.deg2rad([35., 22.5]))
    for k, target in enumerate(prediction[1:]):
        xyz = _optical_numpy(states[:, k+1], car_box_corners(target.position, target.yaw))
        sf, sz = slacks[1:, k]
        # Evaluate physical optical coordinates, not the guarded image surrogate.
        assert np.min(xyz[:, 2]/4.-(.8-sz)) >= -1e-4
        face_residuals = np.abs(xyz[:, :2])/(8.*half_fov)-.85*xyz[:, 2, None]/8.-sf
        assert np.max(face_residuals) <= 1e-4
    assert solution.diagnostics['prediction_slack_max']['fov_normalized'] == pytest.approx(slacks[1].max())


def test_default_point_matches_explicit_point_and_archived_first_command():
    prediction = tuple(CarState(k*.1, [.4*k, 0., 0.], [4., 0., 0.], 0.)
                       for k in range(21))
    initial = DroneState([-9., -1.5, 4.], [4., 0., 0.], .05)
    default = TrackingMPCController(attitude_tau_s=.182514)
    explicit = TrackingMPCController(attitude_tau_s=.182514, visibility_target='point')
    default_solution = default.solve(initial, prediction)
    explicit_solution = explicit.solve(initial, prediction)
    assert default.visibility_target == 'point' and default.corners is None
    np.testing.assert_allclose(default_solution.action, explicit_solution.action, atol=1e-9, rtol=0.)
    np.testing.assert_allclose(default_solution.states, explicit_solution.states, atol=1e-9, rtol=0.)
    # Frozen first command from results/tracking-20261208/team_route/
    # camera_tracking--mujoco_rigid_body--current_state_cv.npz (pre-box study).
    np.testing.assert_allclose(default_solution.action,
                               [1.33553149, 1.26864245, -1.23343372, .10920687],
                               atol=1e-6, rtol=0.)


def test_unknown_visibility_target_is_rejected():
    with pytest.raises(ValueError, match='visibility target'):
        TrackingMPCController(horizon=2, visibility_target='silhouette')
