import casadi as ca
import numpy as np
import pytest

from drone_following.controller import MPCController, SolveFailure, validate_solution, COST_NAMES
from drone_following.forecast import TargetPredictor
from drone_following.parameters import load_config
from drone_following.scenario import car_state
from drone_following.simulation import initial_state
from drone_following.mujoco_plant import MuJoCoPlant


@pytest.fixture
def problem():
    cfg = load_config(); cfg['horizon'] = 3
    controller = MPCController(cfg)
    plant = MuJoCoPlant(initial_state(cfg), cfg['dt'])
    forecast = TargetPredictor(3, .1).predict(car_state(0.))
    return cfg, controller, plant, forecast


def independent_cost(cfg, states, inputs, preferred, outer, forecast, last):
    # NumPy Euler matrices, determinant projection, and explicit stage sum.
    tilt = np.deg2rad(cfg['camera']['tilt_deg'])
    mount = np.array([[0, -np.sin(tilt), np.cos(tilt)], [-1, 0, 0], [0, -np.cos(tilt), -np.sin(tilt)]])
    half_fov = np.tan(np.deg2rad([cfg['camera']['fov_h_deg'], cfg['camera']['fov_v_deg']])/2)
    shape = np.diag([4., .81, .5625])
    distance = 12/np.cos(tilt)
    nominal_j = np.array([[1/distance, 0, 0], [0, 1/distance, 0]])
    area_ref = np.pi*np.sqrt(np.linalg.det(nominal_j @ mount.T @ shape @ mount @ nominal_j.T))
    values = np.zeros(7)
    depths = []
    for k in range(inputs.shape[1]):
        x, u = states[:, k+1], inputs[:, k]
        yaw, roll, pitch = x[6:9]
        rz = lambda a: np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
        ry = np.array([[np.cos(pitch), 0, np.sin(pitch)], [0, 1, 0], [-np.sin(pitch), 0, np.cos(pitch)]])
        rx = np.array([[1, 0, 0], [0, np.cos(roll), -np.sin(roll)], [0, np.sin(roll), np.cos(roll)]])
        camera = rz(yaw) @ ry @ rx @ mount
        center = forecast.positions[k+1]+[0, 0, .75]
        q = camera.T @ (center-x[:3]); xx, yy, z = q; depths.append(z)
        jac = np.array([[1/z, 0, -xx/z**2], [0, 1/z, -yy/z**2]])
        r = camera.T @ rz(forecast.headings[k+1])
        area = np.pi*np.sqrt(np.linalg.det(jac @ r @ shape @ r.T @ jac.T))
        ev = x[3:6]-forecast.velocities[k+1]-np.cross([0, 0, forecast.yaw_rate], x[:3]-center)
        prior = last if k == 0 else inputs[:, k-1]
        residuals = (preferred[:, k], outer[:, k], q[:2]/z/half_fov, area/area_ref-1,
                     ev/3, u/[6, 6, 6, 2], (u-prior)/[6, 6, 6, 2])
        values += [cfg['weights'][name]*np.sum(np.asarray(v)**2) for name, v in zip(COST_NAMES, residuals)]
    return values, np.array(depths)[None, :]


def test_all_seven_costs_match_independent_formula_including_last_stage(problem):
    cfg, controller, plant, forecast = problem
    rng = np.random.default_rng(52)
    states = np.tile(plant.full_state()[:, None], (1, 4))
    states[:3] += forecast.positions.T
    states[7:9, 1:] = rng.uniform(-.15, .15, (2, 3))
    inputs = rng.uniform(-.5, .5, (4, 3))
    preferred, outer = rng.uniform(0, 1, (6, 3)), rng.uniform(0, .1, (6, 3))
    last = np.array([.3, -.2, .4, .1])
    expected, depths = independent_cost(cfg, states, inputs, preferred, outer, forecast, last)
    observed = np.asarray(controller.component_function(states, inputs, preferred, outer, depths,
        forecast.positions.T, forecast.velocities.T, forecast.headings[None, :], forecast.yaw_rate, last)).ravel()
    np.testing.assert_allclose(observed, expected, rtol=1e-12, atol=1e-12)
    assert expected[0] == pytest.approx(5*np.sum(preferred**2))
    assert expected[1] == pytest.approx(1000*np.sum(outer**2))


def test_full_feedback_and_objective_derivatives_at_depth_bound(problem):
    cfg, controller, plant, forecast = problem
    state = plant.full_state(); state[9:12] = [.03, -.02, .04]; state[12] = .03
    solution = controller.solve(state, forecast, np.zeros(4))
    np.testing.assert_allclose(solution.states[:, 0], state, atol=1e-7)
    np.testing.assert_allclose(np.diff(solution.states[12]), .1*solution.inputs[3], atol=1e-7)
    o = controller.opti
    fun = ca.Function('objective_derivatives', [o.x, o.p], [o.f, ca.gradient(o.f, o.x), ca.hessian(o.f, o.x)[0]])
    values, params = np.asarray(o.value(o.x)).ravel(), np.asarray(o.value(o.p)).ravel()
    assert all(np.isfinite(np.asarray(v)).all() for v in fun(values, params))
    # Lifted depths occupy the last N decision variables. Check the physical
    # denominator at its allowed lower bound, without a guarded projection.
    values[-controller.n:] = cfg['min_depth_m']
    assert all(np.isfinite(np.asarray(v)).all() for v in fun(values, params))


@pytest.mark.parametrize('success,values,g', [(False, [1.], [0.]), (True, [np.nan], [0.]), (True, [1.], [1.1])])
def test_reject_bad_solutions(success, values, g):
    with pytest.raises(ValueError):
        validate_solution([np.array(values)], np.array(g), np.array([-1.]), np.array([1.]), success, 1e-4)


def test_cold_retry_preserves_input_and_warm_memory_on_failure(problem, monkeypatch):
    cfg, controller, plant, forecast = problem
    solution = controller.solve(plant.full_state(), forecast, np.zeros(4))
    saved = tuple(a.copy() for a in controller.previous)
    last = np.array([.2, -.1, .3, .4])
    attempts = []
    def fail():
        attempts.append(np.asarray(controller.opti.value(controller.last_input)).ravel())
        raise SolveFailure(dict(accepted=False, reason='test failure', return_status='Maximum_Iterations_Exceeded', solve_ms=1.))
    monkeypatch.setattr(controller, '_solve_once', fail)
    with pytest.raises(SolveFailure) as error:
        controller.solve(plant.full_state(), forecast, last)
    assert len(error.value.diagnostics['attempts']) == 2
    for actual in attempts:
        np.testing.assert_array_equal(actual, last)
    for actual, expected in zip(controller.previous, saved):
        np.testing.assert_array_equal(actual, expected)
