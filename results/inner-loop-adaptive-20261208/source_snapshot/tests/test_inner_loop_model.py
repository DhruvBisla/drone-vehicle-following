"""Geometry and open-loop checks for the illustrative 13-state predictor."""
import inspect

import casadi as ca
import numpy as np
import pytest

from drone_following.inner_loop_model import _make_desired_kinematics, make_inner_loop_step
from drone_following.mujoco_plant import MuJoCoPlant, _desired_rotation
from drone_following.state import DroneState


def _plant_state(plant):
    state, diagnostics = plant.state(), plant.diagnostics()
    return np.r_[state.position, state.velocity, state.yaw,
                 diagnostics['euler_rpy_rad'][:2],
                 diagnostics['angular_velocity_body_rad_s'],
                 diagnostics['yaw_reference_rad']]


def _rotation_from_state(state):
    # Independent quaternion construction from Euler angles, followed by the
    # standard quaternion rotation formula (not the implementation's helper).
    yaw, roll, pitch = state[6:9]
    cy, sy, cr, sr, cp, sp = (np.cos(yaw/2), np.sin(yaw/2), np.cos(roll/2),
                             np.sin(roll/2), np.cos(pitch/2), np.sin(pitch/2))
    w, x, y, z = (cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy,
                   cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


@pytest.mark.parametrize('kwargs', [
    {'dt': 0.}, {'dt': np.nan}, {'dt': True}, {'substeps': 0},
    {'substeps': 2.5}, {'substeps': True}, {'mass': -1.},
    {'gravity': np.inf}, {'max_thrust': 0.}, {'inertia': [.02, .02]},
    {'inertia': [.02, .02, .08]}, {'inertia': [.02, np.nan, .02]},
    {'max_torque': [.8, 0., .3]}, {'attitude_kp': [2., -2., 1.]},
    {'attitude_kd': [.35, .35, np.inf]},
])
def test_invalid_parameters_rejected_before_graph_build(kwargs):
    with pytest.raises(ValueError):
        make_inner_loop_step(**kwargs)


def test_defaults_match_plant_and_hover_has_correct_state_layout():
    model_parameters = inspect.signature(make_inner_loop_step).parameters
    plant_parameters = inspect.signature(MuJoCoPlant).parameters
    for key in ('mass', 'inertia', 'max_thrust', 'max_torque', 'attitude_kp', 'attitude_kd'):
        assert model_parameters[key].default == plant_parameters[key].default
    plant = MuJoCoPlant(DroneState([1., -2., 8.], [.4, -.2, 0.], .7), .1)
    np.testing.assert_array_equal(plant.model.opt.gravity,
                                  [0., 0., -model_parameters['gravity'].default])
    step = make_inner_loop_step()
    state = _plant_state(plant)
    expected = state.copy(); expected[:3] += .1*state[3:6]
    np.testing.assert_allclose(np.asarray(step(state, np.zeros(4))).ravel(), expected, atol=1e-13)
    assert step.size_in(0) == (13, 1) and step.size_in(1) == (4, 1)
    assert step.size_out(0) == (13, 1)
    # Five nested RK4 calls keep the outer graph small rather than expanding
    # continuous dynamics through every integration stage.
    assert step.n_nodes() < 100


def test_desired_rotation_and_analytic_yaw_feedforward_match_plant():
    kinematics = _make_desired_kinematics()
    for force in ([0., 0., 9.81], [4., -3., 13.], [-6., 6., 3.81], [0., 0., 0.]):
        for yaw in (-2., .3, 2.8):
            rotation, omega_per_rate = (np.asarray(a) for a in kinematics(force, yaw))
            expected = _desired_rotation(force, yaw)
            eps = 1e-5  # Same independently computed finite difference as plant.
            derivative = (_desired_rotation(force, yaw+eps)-_desired_rotation(force, yaw-eps))/(2*eps)
            skew = expected.T @ derivative
            expected_omega = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
            np.testing.assert_allclose(rotation, expected, atol=5e-15)
            np.testing.assert_allclose(omega_per_rate.ravel(), expected_omega, atol=1e-10)
            np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-14)


def test_yaw_reference_memory_and_body_momentum_change_prediction():
    step = make_inner_loop_step()
    state = np.zeros(13); state[2] = 8.
    baseline = np.asarray(step(state, np.zeros(4))).ravel()
    offset = state.copy(); offset[12] = .7
    spinning = state.copy(); spinning[11] = 2.
    memory_next = np.asarray(step(offset, np.zeros(4))).ravel()
    spinning_next = np.asarray(step(spinning, np.zeros(4))).ravel()
    assert memory_next[6] > baseline[6]+.02
    assert memory_next[12] == pytest.approx(.7, abs=1e-14)
    assert spinning_next[6] > baseline[6]+.1
    assert 0 < spinning_next[11] < 2.
    next_state = np.asarray(step(state, [0., 0., 0., 2.])).ravel()
    assert 0 < next_state[6] < next_state[12]  # Actual yaw is not yaw-reference integration.
    assert next_state[12] == pytest.approx(.2, abs=1e-14)
    again = np.asarray(step(next_state, [0., 0., 0., 2.])).ravel()
    assert again[12] == pytest.approx(.4, abs=1e-14)


def test_continuous_limit_matches_independent_force_torque_and_body_kinematics():
    state = np.array([1., -2., 8., .4, -.2, .3, .6, .24, -.31, 1.7, -1.2, .9, .85])
    command = np.array([3.2, -2.1, 1.3, -.6])
    h = 1e-7
    next_state = np.asarray(make_inner_loop_step(dt=h, substeps=1)(state, command)).ravel()
    observed_rhs = (next_state-state)/h
    rotation, omega = _rotation_from_state(state), state[9:12]
    force = command[:3]+[0., 0., 9.81]
    desired = _desired_rotation(force, state[12])
    derivative = (_desired_rotation(force, state[12]+1e-5)
                  -_desired_rotation(force, state[12]-1e-5))/(2e-5)
    skew = desired.T @ derivative
    desired_omega = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])*command[3]
    skew_error = .5*(desired.T @ rotation-rotation.T @ desired)
    error = np.array([skew_error[2, 1], skew_error[0, 2], skew_error[1, 0]])
    inertia = np.array([.02, .02, .04])
    gyro = np.cross(omega, inertia*omega)
    requested = -np.array([2., 2., 1.])*error-np.array([.35, .35, .25])*(
        omega-rotation.T @ desired @ desired_omega)+gyro
    torque = np.clip(requested, [-.8, -.8, -.3], [.8, .8, .3])
    thrust = np.clip(force @ rotation[:, 2], 0., 25.)
    np.testing.assert_allclose(observed_rhs[:3], state[3:6], atol=2e-7)
    np.testing.assert_allclose(observed_rhs[3:6], thrust*rotation[:, 2]-[0., 0., 9.81], atol=5e-6)
    np.testing.assert_allclose(observed_rhs[9:12], (torque-gyro)/inertia, atol=3e-5)
    angular_skew = np.array([[0., -omega[2], omega[1]],
                             [omega[2], 0., -omega[0]], [-omega[1], omega[0], 0.]])
    np.testing.assert_allclose((_rotation_from_state(next_state)-rotation)/h,
                               rotation @ angular_skew, atol=3e-6)
    assert observed_rhs[12] == pytest.approx(command[3], abs=1e-8)


def test_jacobian_and_hessian_are_finite_at_regular_operating_points():
    step = make_inner_loop_step()
    variables = ca.MX.sym('state_and_command', 17)
    prediction = step(variables[:13], variables[13:])
    derivative = ca.Function('inner_loop_derivatives', [variables],
                             [prediction, ca.jacobian(prediction, variables),
                              ca.hessian(ca.sumsqr(prediction), variables)[0]])
    examples = [
        np.r_[[0., 0., 8.], np.zeros(14)],
        np.array([1., -2., 8., .4, -.2, .3, .6, .24, -.31, .2, -.1, .4, .8,
                  1.2, -.7, .6, -.3]),
        np.array([0., 0., 8., 1., -1., -.4, -.7, -.2, .3, -.5, .8, -.4, .2,
                  6., -5., 5., 1.7]),
    ]
    for value in examples:
        assert all(np.isfinite(np.asarray(a)).all() for a in derivative(value))
    value = examples[1]
    analytic = np.asarray(derivative(value)[1])
    for column in (6, 7, 8, 9, 10, 11, 12, 13, 16):
        perturbation = np.zeros(17); perturbation[column] = 1e-6
        upper, lower = value+perturbation, value-perturbation
        finite_difference = (np.asarray(step(upper[:13], upper[13:]))
                             -np.asarray(step(lower[:13], lower[13:]))).ravel()/2e-6
        np.testing.assert_allclose(analytic[:, column], finite_difference, atol=2e-7, rtol=2e-6)


@pytest.mark.parametrize('commands', [
    [[0., 0., 0., 0.]]*2,
    [[4., -3., 1., .8]]*8+[[-3., 2., 0., -1.]]*8,
    [[6., 0., 0., 2.]]*6+[[-6., 0., 0., -2.]]*6,
])
def test_one_step_predictions_against_mujoco_open_loop(commands):
    plant = MuJoCoPlant(DroneState([0., 0., 8.], [.2, -.1, 0.], .3), .1)
    step, fine = make_inner_loop_step(), make_inner_loop_step(substeps=50)
    errors, refinements = [], []
    for command in commands:
        state = _plant_state(plant)
        predicted = np.asarray(step(state, command)).ravel()
        refinements.append(predicted-np.asarray(fine(state, command)).ravel())
        plant.step(command[:3], command[3])
        error = _plant_state(plant)-predicted
        error[6] = np.arctan2(np.sin(error[6]), np.cos(error[6]))
        errors.append(error)
    maximum = np.max(np.abs(errors), axis=0)
    # Continuous RK4 and plant discrete control/integration differ. These
    # bounds verify a small sampled set, not all admissible trajectories.
    assert maximum[:3].max() < .001
    assert maximum[3:6].max() < .005
    assert maximum[6:9].max() < .004
    assert maximum[9:12].max() < .025
    assert maximum[12] < 1e-12
    refinement = np.max(np.abs(refinements), axis=0)
    assert refinement[:6].max() < .0003
    assert refinement[6:9].max() < .0005
    assert refinement[9:12].max() < .002


@pytest.mark.parametrize('az,expected_net', [(30., 25.-9.81), (-15., -9.81)])
def test_collective_thrust_clipping_matches_mujoco(az, expected_net):
    # Deliberately beyond the MPC command bounds to exercise both actuator
    # clips independently; these are not proposed controller commands.
    plant = MuJoCoPlant(DroneState([0., 0., 8.], [0., 0., 0.], .3), .1)
    state = _plant_state(plant)
    predicted = np.asarray(make_inner_loop_step()(state, [0., 0., az, 0.])).ravel()
    plant.step([0., 0., az], 0.)
    actual = _plant_state(plant)
    assert predicted[5] == pytest.approx(.1*expected_net, abs=1e-12)
    assert actual[5] == pytest.approx(predicted[5], abs=1e-12)
    # Semi-implicit position update in the plant produces this known offset
    # for constant vertical acceleration, rather than a force-model error.
    assert actual[2]-predicted[2] == pytest.approx(.5*.1*.002*expected_net, abs=1e-11)
    assert plant.diagnostics()['thrust_saturation_steps'] == 50
