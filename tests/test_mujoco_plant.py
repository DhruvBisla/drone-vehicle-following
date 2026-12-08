"""Physical/interface checks, not claims of real-vehicle or MPC validation."""

import json

import mujoco
import numpy as np
import pytest

from drone_following.mujoco_plant import MuJoCoPlant
from drone_following.state import CarState, DroneState
from drone_following.team_mpc import world_to_camera


def initial(position=(0., 0., 5.), velocity=(0., 0., 0.), yaw=0.):
    return DroneState(position, velocity, yaw)


def test_sustained_hover_preserves_state_and_unit_quaternion():
    start = initial(yaw=.4)
    plant = MuJoCoPlant(start, control_dt=.1)
    for _ in range(30):
        state = plant.step([0., 0., 0.], 0.)
    np.testing.assert_allclose(state.position, start.position, atol=1e-9)
    np.testing.assert_allclose(state.velocity, [0, 0, 0], atol=1e-9)
    assert state.yaw == pytest.approx(.4, abs=1e-9)
    diagnostic = plant.diagnostics()
    assert diagnostic['last_thrust_N'] == pytest.approx(9.81)
    assert diagnostic['thrust_saturation_steps'] == 0
    assert np.linalg.norm(diagnostic['quaternion_wxyz']) == pytest.approx(1., abs=1e-12)
    json.dumps(diagnostic, allow_nan=False)


def test_acceleration_requires_tilt_and_has_finite_attitude_lag():
    plant = MuJoCoPlant(initial(), .1)
    early = plant.step([2., 0., 0.], 0.)
    assert 0 < early.velocity[0] < .2  # Not an instantaneous double integrator.
    for _ in range(19):
        state = plant.step([2., 0., 0.], 0.)
    diagnostic = plant.diagnostics()
    assert np.all(np.isfinite(state.position))
    assert state.position[0] > 2.5 and state.velocity[0] > 3.
    assert diagnostic['euler_rpy_rad'][1] == pytest.approx(np.arctan2(2., 9.81), abs=.01)
    assert abs(diagnostic['euler_rpy_rad'][0]) < .001
    assert np.linalg.norm(diagnostic['quaternion_wxyz']) == pytest.approx(1., abs=1e-10)
    # Applied acceleration eventually matches the net command, despite transient lag.
    old_velocity = state.velocity.copy()
    new_velocity = plant.step([2., 0., 0.], 0.).velocity
    np.testing.assert_allclose((new_velocity-old_velocity)/.1, [2, 0, 0], atol=.02)


def test_limits_bound_actual_applied_wrench_and_record_saturation():
    plant = MuJoCoPlant(initial(), .1, max_thrust=12., max_torque=(.01, .01, .01))
    for _ in range(3):
        state = plant.step([100., 100., 100.], 2.)
    diagnostic = plant.diagnostics()
    assert diagnostic['thrust_saturation_steps'] > 0
    assert diagnostic['torque_saturation_steps'] > 0
    assert 0 <= diagnostic['last_thrust_N'] <= 12.
    assert diagnostic['max_applied_thrust_N'] <= 12.
    assert np.all(np.abs(diagnostic['last_torque_body_Nm']) <= .01)
    assert np.all(np.asarray(diagnostic['max_abs_applied_torque_body_Nm']) <= .01)
    assert np.all(np.isfinite(state.velocity))


def test_camera_matches_team_yaw_only_model_at_level_attitude():
    state = initial(position=(-9., -1.5, 4.), yaw=.23)
    plant = MuJoCoPlant(state, .1, camera_tilt_deg=25.)
    point = np.array([3., 1., 0.])
    uv, depth = plant.camera_coordinates(point)
    optical = np.array([float(x) for x in world_to_camera(
        state.position, state.yaw, point, np.deg2rad(25.))])
    np.testing.assert_allclose(uv, optical[:2]/optical[2], atol=1e-12)
    assert depth == pytest.approx(optical[2])
    behind = state.position - (point-state.position)
    invisible, negative_depth = plant.camera_coordinates(behind)
    assert negative_depth < 0 and np.all(np.isnan(invisible))


def test_camera_includes_actual_attitude_and_common_translation():
    plant = MuJoCoPlant(initial(), .1)
    for _ in range(5):
        plant.step([2., -1., 0.], .3)
    point = np.array([8., 1., 0.])
    uv, depth = plant.camera_coordinates(point)
    body_rotation = plant.data.xmat[plant.model.body('drone').id].reshape(3, 3)
    relative_body = body_rotation.T @ (point-plant.state().position)
    tilt = np.deg2rad(25.)
    x, y, z = relative_body
    expected = np.array([-y, -np.sin(tilt)*x-np.cos(tilt)*z,
                         np.cos(tilt)*x-np.sin(tilt)*z])
    np.testing.assert_allclose(uv, expected[:2]/expected[2], atol=1e-12)
    assert depth == pytest.approx(expected[2])
    # Changing only the coordinate origin preserves projection. This test directly
    # sets a translated test pose; the production plant never resets pose in step.
    offset = np.array([1000., -2000., 300.])
    plant.data.qpos[:3] += offset
    mujoco.mj_forward(plant.model, plant.data)
    np.testing.assert_allclose(plant.camera_coordinates(point+offset)[0], uv, atol=1e-10)


def test_free_joint_angular_velocity_is_body_local_and_car_is_visual_only():
    plant = MuJoCoPlant(initial(yaw=np.pi/2), .1)
    plant.data.qvel[3:6] = [1., 0., 0.]
    mujoco.mj_forward(plant.model, plant.data)
    world_velocity, local_velocity = np.zeros(6), np.zeros(6)
    body_id = plant.model.body('drone').id
    mujoco.mj_objectVelocity(plant.model, plant.data, mujoco.mjtObj.mjOBJ_BODY, body_id, world_velocity, 0)
    mujoco.mj_objectVelocity(plant.model, plant.data, mujoco.mjtObj.mjOBJ_BODY, body_id, local_velocity, 1)
    np.testing.assert_allclose(local_velocity[:3], [1, 0, 0], atol=1e-12)
    np.testing.assert_allclose(world_velocity[:3], [0, 1, 0], atol=1e-12)
    before = plant.data.qpos.copy()
    plant.set_car(CarState(0., [12., 3., 0.], [0, 0, 0], .5))
    np.testing.assert_array_equal(plant.data.qpos, before)


def test_yaw_rate_is_executed_through_torque_dynamics():
    plant = MuJoCoPlant(initial(), .1)
    for _ in range(20):
        state = plant.step([0., 0., 0.], .3)
    assert state.yaw == pytest.approx(.6, abs=.04)
    assert abs(plant.diagnostics()['angular_velocity_body_rad_s'][2]-.3) < .02
    np.testing.assert_allclose(state.position, [0, 0, 5], atol=1e-9)


def test_substeps_cover_outer_interval_exactly_and_invalid_input_is_rejected():
    plant = MuJoCoPlant(initial(), .013)
    plant.step([0, 0, 0], 0.)
    assert plant.physics_dt <= .002
    assert plant.data.time == pytest.approx(.013, abs=1e-12)
    with pytest.raises(ValueError, match='physics_dt'):
        MuJoCoPlant(initial(), .1, physics_dt=.01)
    with pytest.raises(ValueError):
        plant.step([np.nan, 0, 0], 0.)
