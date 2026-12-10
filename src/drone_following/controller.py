"""Nonlinear MPC with preferred/outer regions and physical camera projection."""
from dataclasses import dataclass
import time

import casadi as ca
import numpy as np

from .geometry import (camera_rotation, car_center, ellipsoid_area, face_excursions,
                       optical_coordinates, project, reference_area,
                       relative_position, relative_velocity, rotation)
from .inner_loop_model import make_inner_loop_step
from .parameters import CONTROL_LIMITS, GRAVITY, PHYSICS


COST_NAMES = ('preferred', 'outer', 'center', 'area', 'velocity', 'effort', 'change')


class SolveFailure(RuntimeError):
    def __init__(self, diagnostics):
        self.diagnostics = diagnostics
        super().__init__(diagnostics['reason'])


@dataclass
class ControlSolution:
    states: np.ndarray
    inputs: np.ndarray
    preferred_slack: np.ndarray
    outer_slack: np.ndarray
    diagnostics: dict

    @property
    def action(self):
        return self.inputs[:, 0].copy()


def validate_solution(arrays, constraints, lower, upper, success, tolerance):
    if not success:
        raise ValueError('Solver did not report success')
    if np.any(np.isnan(lower)) or np.any(np.isnan(upper)):
        raise ValueError('Constraint bounds contain NaN')
    if any(not np.all(np.isfinite(a)) for a in [*arrays, constraints]):
        raise ValueError('Solver returned non-finite values')
    residual = float(max(0., np.max(lower-constraints), np.max(constraints-upper)))
    if residual > tolerance:
        raise ValueError(f'Constraint residual {residual:.3g} exceeds {tolerance:.3g}')
    return residual


class MPCController:
    def __init__(self, config):
        self.cfg = config
        self.n, self.dt = config['horizon'], config['dt']
        self.camera, self.region = config['camera'], config['region']
        self.area_reference = reference_area(self.camera)
        self.predict_step = make_inner_loop_step(dt=self.dt)
        self.previous = None
        o = self.opti = ca.Opti()
        self.X, self.U = o.variable(13, self.n+1), o.variable(4, self.n)
        self.preferred, self.outer = o.variable(6, self.n), o.variable(6, self.n)
        # Lifting Z makes its positivity a simple variable bound. IPOPT keeps
        # trial denominators positive, and the equality preserves physical Z.
        self.depth = o.variable(1, self.n)
        self.initial, self.last_input = o.parameter(13), o.parameter(4)
        self.car, self.velocity = o.parameter(3, self.n+1), o.parameter(3, self.n+1)
        self.heading, self.turn_rate = o.parameter(1, self.n+1), o.parameter()
        o.subject_to(self.X[:, 0] == self.initial)
        o.subject_to(ca.vec(self.preferred) >= 0.)
        o.subject_to(ca.vec(self.outer) >= 0.)
        o.subject_to(ca.vec(self.depth) >= config['min_depth_m'])
        weights = config['weights']
        components = ca.MX.zeros(len(COST_NAMES), 1)
        limit = ca.DM(CONTROL_LIMITS)
        for k in range(self.n):
            nxt, u = self.X[:, k+1], self.U[:, k]
            o.subject_to(nxt == self.predict_step(self.X[:, k], u))
            o.subject_to(o.bounded(-limit, u, limit))
            o.subject_to(nxt[2] >= config['min_altitude_m'])
            o.subject_to(ca.sumsqr(nxt[3:6]) <= config['max_speed_mps']**2)
            tilt = np.deg2rad(config['max_tilt_deg'])
            o.subject_to(o.bounded(-tilt, nxt[7:9], tilt))
            o.subject_to(ca.sumsqr(u[:2]) <= ((GRAVITY+u[2])*np.tan(tilt))**2)
            o.subject_to(ca.sumsqr(u[:3]+ca.DM([0., 0., GRAVITY])) <=
                         (PHYSICS['max_thrust']/PHYSICS['mass'])**2)
            center = car_center(self.car[:, k+1])
            relative = relative_position(nxt[:3], center, self.heading[0, k+1])
            for prefix, slack in [('preferred', self.preferred[:, k]), ('outer', self.outer[:, k])]:
                o.subject_to(relative <= ca.DM(self.region[prefix+'_max'])+slack[:3])
                o.subject_to(-relative <= -ca.DM(self.region[prefix+'_min'])+slack[3:])
            optical = optical_coordinates(nxt, center, self.camera)
            o.subject_to(self.depth[0, k] == optical[2])
            image_point = ca.vertcat(optical[:2], self.depth[0, k])
            image = project(image_point, self.camera)
            vehicle_to_camera = camera_rotation(nxt, self.camera).T @ rotation(0., 0., self.heading[0, k+1])
            area = ellipsoid_area(image_point, vehicle_to_camera)
            ev = relative_velocity(nxt[:3], nxt[3:6], center, self.velocity[:, k+1], self.turn_rate)
            prior = self.last_input if k == 0 else self.U[:, k-1]
            residuals = (self.preferred[:, k], self.outer[:, k], image,
                         area/self.area_reference-1., ev/3., u/limit, (u-prior)/limit)
            components += ca.vertcat(*[weights[name]*ca.sumsqr(value)
                                       for name, value in zip(COST_NAMES, residuals)])
        o.minimize(ca.sum1(components))
        self.component_function = ca.Function('cost_components',
            [self.X, self.U, self.preferred, self.outer, self.depth, self.car,
             self.velocity, self.heading, self.turn_rate, self.last_input], [components])
        o.solver('ipopt', {'expand': True, 'print_time': False, 'detect_simple_bounds': True},
                 {'print_level': 0, 'max_iter': 250, 'mu_strategy': 'adaptive',
                  'bound_relax_factor': 0., 'check_derivatives_for_naninf': 'yes'})

    def _set_parameters(self, state, forecast, previous_input):
        state, previous_input = np.asarray(state, float), np.asarray(previous_input, float)
        if state.shape != (13,) or not np.isfinite(state).all():
            raise ValueError('Require finite full 13-state feedback')
        if previous_input.shape != (4,) or not np.isfinite(previous_input).all():
            raise ValueError('Require the actual previous four-component command')
        if len(forecast.times) != self.n+1 or not np.allclose(np.diff(forecast.times), self.dt, rtol=0, atol=1e-8):
            raise ValueError('Require N+1 forecast samples at the controller interval')
        for parameter, value in [(self.initial, state), (self.last_input, previous_input),
                                 (self.car, forecast.positions.T), (self.velocity, forecast.velocities.T),
                                 (self.heading, forecast.headings[None, :]), (self.turn_rate, forecast.yaw_rate)]:
            self.opti.set_value(parameter, value)
        return state

    def _set_guess(self, state, forecast, cold):
        if cold or self.previous is None:
            states, inputs = np.empty((13, self.n+1)), np.zeros((4, self.n))
            states[:, 0] = state
            for k in range(self.n):
                states[:, k+1] = np.asarray(self.predict_step(states[:, k], inputs[:, k])).ravel()
            preferred, outer = np.zeros((6, self.n)), np.zeros((6, self.n))
        else:
            states, inputs, preferred, outer = [np.column_stack([a[:, 1:], a[:, -1]]) for a in self.previous]
            states[:, 0] = state
        depths = np.empty((1, self.n))
        for k in range(self.n):
            x = states[:, k+1]
            center = car_center(ca.DM(forecast.positions[k+1]))
            z = float(optical_coordinates(ca.DM(x), center, self.camera)[2])
            if z < self.cfg['min_depth_m']*1.1:
                forward = np.asarray(camera_rotation(ca.DM(x), self.camera))[:, 2]
                x[:3] -= (self.cfg['min_depth_m']*1.1-z)*forward
            depths[0, k] = float(optical_coordinates(ca.DM(x), center, self.camera)[2])
            r = np.asarray(relative_position(ca.DM(x[:3]), center, forecast.headings[k+1])).ravel()
            for prefix, slack in [('preferred', preferred), ('outer', outer)]:
                slack[:, k] = np.maximum(slack[:, k], face_excursions(r, self.region[prefix+'_min'], self.region[prefix+'_max']))
        for variable, value in [(self.X, states), (self.U, inputs), (self.preferred, preferred),
                                (self.outer, outer), (self.depth, depths)]:
            self.opti.set_initial(variable, value)
        self.opti.set_initial(self.opti.lam_g, 0.)

    def solve(self, state, forecast, previous_input):
        state = self._set_parameters(state, forecast, previous_input)
        attempts, started = [], time.perf_counter()
        for attempt in range(2):
            self._set_guess(state, forecast, cold=attempt == 1)
            try:
                result = self._solve_once()
            except SolveFailure as failure:
                attempts.append(failure.diagnostics)
                if attempt == 1 or failure.diagnostics['return_status'] in ('NonIpopt_Exception_Thrown', 'User_Requested_Stop'):
                    raise SolveFailure(dict(accepted=False, reason=failure.diagnostics['reason'],
                                            attempts=attempts, solve_ms=1000*(time.perf_counter()-started))) from failure
            else:
                attempts.append(result.diagnostics.copy())
                result.diagnostics.update(attempts=attempts, solve_ms=1000*(time.perf_counter()-started))
                self.previous = tuple(a.copy() for a in (result.states, result.inputs, result.preferred_slack, result.outer_slack))
                return result

    def _solve_once(self):
        o, started = self.opti, time.perf_counter()
        try:
            solution = o.solve()
            stats = o.stats()
            arrays = [np.asarray(solution.value(v)).reshape(shape) for v, shape in
                      [(self.X, (13, self.n+1)), (self.U, (4, self.n)),
                       (self.preferred, (6, self.n)), (self.outer, (6, self.n)), (self.depth, (1, self.n))]]
            value = float(solution.value(o.f))
            residual = validate_solution([*arrays, value], np.asarray(solution.value(o.g)).ravel(),
                         np.asarray(solution.value(o.lbg)).ravel(), np.asarray(solution.value(o.ubg)).ravel(),
                         stats.get('success', False), self.cfg['constraint_tolerance'])
            costs = np.asarray(self.component_function(*arrays, solution.value(self.car),
                         solution.value(self.velocity), solution.value(self.heading),
                         solution.value(self.turn_rate), solution.value(self.last_input))).ravel()
            if not np.isfinite(costs).all():
                raise ValueError('Non-finite objective components')
        except (RuntimeError, ValueError) as exc:
            try:
                stats = o.stats()
            except RuntimeError:
                stats = {}
            raise SolveFailure(dict(accepted=False, reason=str(exc),
                                    return_status=stats.get('return_status', 'exception'),
                                    solve_ms=1000*(time.perf_counter()-started))) from exc
        return ControlSolution(*arrays[:4], dict(accepted=True, return_status=stats['return_status'],
                    iterations=int(stats.get('iter_count', 0)), max_constraint_residual=residual,
                    objective=value, cost_components=dict(zip(COST_NAMES, map(float, costs))),
                    solve_ms=1000*(time.perf_counter()-started)))
