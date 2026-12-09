"""Attitude-aware, reference-tracking MPC: a separate research candidate.

Model structure: Kamel, Burri & Siegwart, IFAC 2017, doi:10.1016/j.ifacol.2017.08.849
(first-order inner attitude response). Camera/objective inspiration: Falanga
et al., IROS 2018, doi:10.1109/IROS.2018.8593739 (image location and motion).
This is our reduced model and objective, not a reproduction of either paper.
Weights/scales are explicit project design choices, not literature constants.

State order is [p_world(3), v_world(3), yaw, roll, pitch]. The commanded net
acceleration sets desired force/tilt; thrust acts along the predicted body z.
Roll/pitch lag is a local approximation to the separate MuJoCo attitude loop.
"""
import time

import casadi as ca
import numpy as np

from .controller import ControlSolution, SolveFailure, validate_solution
from .target_geometry import car_box_corners
from .framing import (camera_mount, ellipsoid_area, reference_areas, relative_position,
                      validate_region, validate_braking_guard, vertical_braking_margin)


def rotation_rpy(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = ca.cos(roll), ca.sin(roll), ca.cos(pitch), ca.sin(pitch), ca.cos(yaw), ca.sin(yaw)
    return ca.vertcat(ca.horzcat(cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
                      ca.horzcat(sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
                      ca.horzcat(-sp, cp*sr, cp*cr))


def optical_coordinates(state, point, tilt):
    body = rotation_rpy(state[7], state[8], state[6]).T @ (point-state[:3])
    ct, st = np.cos(tilt), np.sin(tilt)
    return ca.vertcat(-body[1], -(st*body[0]+ct*body[2]), ct*body[0]-st*body[2])


def lag_step(state, action, dt, tau):
    """Midpoint force integration with exact first-order roll/pitch response.

    The desired rotation matches the plant's exact Euler-yaw construction.
The yaw-rate response is still idealized; no actuator/hardware accuracy claim.
"""
    force = action[:3]+ca.DM([0., 0., 9.81])
    b3 = force/ca.sqrt(ca.dot(force, force)+1e-12)
    cy, sy = ca.cos(state[6]), ca.sin(state[6])
    desired_roll = ca.asin(sy*b3[0]-cy*b3[1])
    desired_pitch = ca.atan2(cy*b3[0]+sy*b3[1], b3[2])
    desired = ca.vertcat(desired_roll, desired_pitch)
    tilt_mid = desired+(state[7:9]-desired)*np.exp(-.5*dt/tau)
    tilt_next = desired+(state[7:9]-desired)*np.exp(-dt/tau)
    r_mid = rotation_rpy(tilt_mid[0], tilt_mid[1], state[6]+.5*dt*action[3])
    actual_b3 = r_mid[:, 2]
    # Same projection law as the ideal collective-thrust adapter in MuJoCo.
    acceleration = ca.dot(force, actual_b3)*actual_b3-ca.DM([0., 0., 9.81])
    return ca.vertcat(state[:3]+dt*state[3:6]+.5*dt**2*acceleration,
                      state[3:6]+dt*acceleration, state[6]+dt*action[3], tilt_next)


def following_references(prediction, distance, tilt_deg, target_height_m=0.):
    """Behind/above car reference consistent with the level camera optical axis.

    Finite differences of the *predicted offset position*, not car velocity alone,
    include the extra velocity needed as the desired following offset turns.
    """
    car = np.array([s.position for s in prediction])
    yaw = np.array([s.yaw for s in prediction])
    horizontal = distance*np.cos(np.deg2rad(tilt_deg))
    height = distance*np.sin(np.deg2rad(tilt_deg))+target_height_m
    reference = car + np.column_stack([-horizontal*np.cos(yaw), -horizontal*np.sin(yaw), np.full(len(yaw), height)])
    dt = prediction[1].timestamp-prediction[0].timestamp
    velocity = np.gradient(reference, dt, axis=0, edge_order=1)
    return reference, velocity


class TrackingMPCController:
    def __init__(self, horizon=20, dt=.1, constraint_tolerance=1e-4,
                 attitude_tau_s=.18, d_ref=8., d_min=4., cam_tilt_deg=25.,
                 fov_h_deg=70., fov_v_deg=45., fov_margin=.85,
                 max_tilt_deg=35., max_speed_mps=15., weights=None,
                 prediction_model='attitude_lag', visibility_target='point',
                 following_objective='fixed', following_region=None,
                 target_height_m=0., min_center_depth_m=None,
                 outer_constraint_mode='hard', outer_slack_weight=1000.,
                 vertical_braking_guard=None, braking_constraint_mode='hard',
                 braking_slack_weight=1000., inner_loop_substeps=5, solver_mu_strategy='monotone',
                 cold_restart_on_failure=False, inner_loop_torque_smoothing_Nm=0.):
        if not isinstance(horizon, int) or horizon < 2 or not np.isfinite(dt) or dt <= 0:
            raise ValueError('Require integer horizon >= 2 and finite dt > 0')
        if not np.isfinite(attitude_tau_s) or attitude_tau_s <= 0 or not np.isfinite(constraint_tolerance) or constraint_tolerance <= 0:
            raise ValueError('Require positive finite attitude lag and constraint tolerance')
        if not (0 < d_min < d_ref and 0 < cam_tilt_deg < 90 and 0 < max_tilt_deg < 80 and max_speed_mps > 0):
            raise ValueError('Invalid reference distance, camera, tilt or speed limit')
        if not (0 < fov_h_deg < 180 and 0 < fov_v_deg < 180 and 0 < fov_margin <= 1):
            raise ValueError('Invalid field of view')
        if prediction_model not in ('attitude_lag', 'double_integrator', 'inner_loop'):
            raise ValueError('Unknown prediction model')
        if not isinstance(inner_loop_substeps, int) or isinstance(inner_loop_substeps, bool) or not 1 <= inner_loop_substeps <= 50:
            raise ValueError('Inner-loop substeps must be an integer in [1,50]')
        if visibility_target not in ('point', 'box'):
            raise ValueError('Unknown visibility target')
        self.visibility_target = visibility_target
        if following_objective not in ('fixed', 'region'):
            raise ValueError('Unknown following objective')
        if not np.isfinite(target_height_m) or target_height_m < 0:
            raise ValueError('Target height must be finite and nonnegative')
        self.region = None if following_region is None else validate_region(following_region)
        if outer_constraint_mode not in ('hard', 'soft'):
            raise ValueError('Outer constraint mode must be hard or soft')
        if outer_constraint_mode == 'soft' and self.region is None:
            raise ValueError('Soft outer constraints require region bounds')
        if not np.isfinite(outer_slack_weight) or outer_slack_weight <= 0:
            raise ValueError('Outer slack weight must be positive and finite')
        self.outer_constraint_mode, self.outer_slack_weight = outer_constraint_mode, outer_slack_weight
        self.vertical_braking_guard = validate_braking_guard(vertical_braking_guard)
        if braking_constraint_mode not in ('hard', 'soft'):
            raise ValueError('Braking constraint mode must be hard or soft')
        if braking_constraint_mode == 'soft' and self.vertical_braking_guard is None:
            raise ValueError('Soft braking constraints require a braking guard')
        if not np.isfinite(braking_slack_weight) or braking_slack_weight <= 0:
            raise ValueError('Braking slack weight must be positive and finite')
        self.braking_constraint_mode, self.braking_slack_weight = braking_constraint_mode, braking_slack_weight
        if following_objective == 'region' and self.region is None:
            raise ValueError('Region objective requires region bounds')
        if min_center_depth_m is not None and (not np.isfinite(min_center_depth_m) or min_center_depth_m <= 0):
            raise ValueError('Minimum center depth must be positive and finite')
        self.following_objective, self.target_height_m = following_objective, target_height_m
        if solver_mu_strategy not in ('monotone', 'adaptive'):
            raise ValueError('Solver mu strategy must be monotone or adaptive')
        self.solver_mu_strategy = solver_mu_strategy
        if not isinstance(cold_restart_on_failure, bool):
            raise ValueError('cold_restart_on_failure must be boolean')
        self.cold_restart_on_failure = cold_restart_on_failure
        self.prediction_model = prediction_model
        self.nx = 13 if prediction_model == 'inner_loop' else 9
        self.n, self.dt, self.tolerance = horizon, dt, constraint_tolerance
        self.d_ref, self.tilt_deg = d_ref, cam_tilt_deg
        self.weights = dict(position=4., velocity=1., image=4., image_motion=.2,
                            acceleration=.3, yaw_rate=.2, input_change=.6, terminal=3., slack=1000., image_area=0.)
        if weights is not None:
            if set(weights)-self.weights.keys(): raise ValueError('Unknown objective weight')
            self.weights.update(weights)
        if any(not np.isfinite(w) or w < 0 for w in self.weights.values()): raise ValueError('Weights must be finite and nonnegative')
        w = self.weights
        self.area_reference = reference_areas(d_ref, cam_tilt_deg)
        self.opti = o = ca.Opti()
        self.X, self.U, self.slack = o.variable(self.nx, horizon+1), o.variable(4, horizon), o.variable(3, horizon)
        self.initial, self.car, self.refp, self.refv = o.parameter(self.nx), o.parameter(3, horizon+1), o.parameter(3, horizon+1), o.parameter(3, horizon+1)
        self.corners = o.parameter(24, horizon+1) if visibility_target == 'box' else None
        self.car_yaw = o.parameter(1, horizon+1) if self.region is not None or w['image_area'] else None
        self.region_slack = o.variable(6, horizon) if following_objective == 'region' else None
        self.outer_slack = o.variable(6, horizon) if outer_constraint_mode == 'soft' else None
        self.braking_slack = o.variable(1, horizon) if braking_constraint_mode == 'soft' else None
        self.previous_region = None
        self.previous_outer = None
        self.previous_braking = None
        if self.region_slack is not None:
            o.subject_to(ca.vec(self.region_slack) >= 0)
        if self.outer_slack is not None:
            o.subject_to(ca.vec(self.outer_slack) >= 0)
        if self.braking_slack is not None:
            o.subject_to(ca.vec(self.braking_slack) >= 0)
        self.last_input = o.parameter(4)
        self.previous, self.last_action = None, np.zeros(4)
        o.subject_to(self.X[:, 0] == self.initial)
        o.subject_to(ca.vec(self.slack) >= 0)
        tan_fov = np.tan(np.deg2rad([fov_h_deg, fov_v_deg])/2)
        tilt = np.deg2rad(cam_tilt_deg)

        def image_point(state, target):
            xyz = optical_coordinates(state, target+ca.DM([0., 0., target_height_m]), tilt)
            # Finite smooth denominator; visibility is separately constrained.
            guarded = .5*(xyz[2]+ca.sqrt(xyz[2]**2+.2**2))+.1
            return ca.vertcat(xyz[0]/(guarded*tan_fov[0]), xyz[1]/(guarded*tan_fov[1])), xyz

        previous_image, _ = image_point(self.X[:, 0], self.car[:, 0])
        objective = 0
        if prediction_model == 'inner_loop':
            from .inner_loop_model import make_inner_loop_step
            inner_step = make_inner_loop_step(dt=dt, substeps=inner_loop_substeps, torque_smoothing_Nm=inner_loop_torque_smoothing_Nm)
        def model_step(x, u):
            if prediction_model == 'inner_loop': return inner_step(x, u)
            if prediction_model == 'attitude_lag': return lag_step(x, u, dt, attitude_tau_s)
            return ca.vertcat(x[:3]+dt*x[3:6]+.5*dt**2*u[:3], x[3:6]+dt*u[:3], x[6]+dt*u[3], 0., 0.)
        for k in range(horizon):
            x, u, nxt = self.X[:, k], self.U[:, k], self.X[:, k+1]
            o.subject_to(nxt == model_step(x, u))
            o.subject_to(o.bounded(-6., u[:3], 6.))
            o.subject_to(o.bounded(-2., u[3], 2.))
            o.subject_to(nxt[2] >= 2.)
            if self.vertical_braking_guard is not None:
                braking_margin = vertical_braking_margin(nxt[2], nxt[5], self.vertical_braking_guard)
                if self.braking_slack is None:
                    o.subject_to(braking_margin >= 0.)
                else:
                    o.subject_to(braking_margin+self.braking_slack[0, k] >= 0.)
                    normalized_braking = self.braking_slack[0, k]/1.  # 1 m scale
                    objective += braking_slack_weight*(normalized_braking+normalized_braking**2)
            o.subject_to(ca.sumsqr(nxt[3:6]) <= max_speed_mps**2)
            # Coupled thrust-direction feasibility prevents simultaneous large
            # horizontal acceleration and near-freefall vertical commands.
            o.subject_to(ca.sumsqr(u[:2]) <= ((9.81+u[2])*np.tan(np.deg2rad(max_tilt_deg)))**2)
            o.subject_to(ca.sumsqr(u[:3]+ca.DM([0., 0., 9.81])) <= 25.**2)
            o.subject_to(o.bounded(-np.deg2rad(max_tilt_deg), nxt[7:9], np.deg2rad(max_tilt_deg)))
            image, xyz = image_point(nxt, self.car[:, k+1])
            if min_center_depth_m is not None:
                o.subject_to(xyz[2] >= min_center_depth_m)
            dist_squared = ca.sumsqr(nxt[:3]-self.car[:, k+1])
            sd, sf, sz = self.slack[0, k], self.slack[1, k], self.slack[2, k]
            # All slacks are nondimensional; scaling is explicit and recorded.
            o.subject_to(dist_squared/d_min**2 >= 1.-sd)
            # Only the constrained geometry changes in the box ablation. Keep
            # the ground-reference image cost, separation, and three stage
            # slacks. Sharing sf/sz across corners penalizes the worst face
            # violation without multiplying the slack weight by eight.
            visible_points = ([xyz] if self.corners is None else [
                optical_coordinates(nxt, self.corners[3*i:3*i+3, k+1], tilt)
                for i in range(8)])
            for optical in visible_points:
                o.subject_to(optical[2]/d_min >= .8-sz)
                for j in range(2):
                    o.subject_to(optical[j]/(d_ref*tan_fov[j]) <= fov_margin*optical[2]/d_ref+sf)
                    o.subject_to(-optical[j]/(d_ref*tan_fov[j]) <= fov_margin*optical[2]/d_ref+sf)
            position_error = (nxt[:3]-self.refp[:, k+1])/ca.DM([2., 2., 1.])
            if self.region is not None:
                relative = relative_position(nxt[:3], self.car[:, k+1], self.car_yaw[0, k+1], target_height_m)
                if self.outer_slack is None:
                    o.subject_to(o.bounded(ca.DM(self.region['outer_min']), relative, ca.DM(self.region['outer_max'])))
                else:
                    # Six face violations in meters: +x,+y,+z,-x,-y,-z.
                    # This is a penalized operating region, not a safety set.
                    o.subject_to(relative <= ca.DM(self.region['outer_max'])+self.outer_slack[:3, k])
                    o.subject_to(-relative <= -ca.DM(self.region['outer_min'])+self.outer_slack[3:, k])
                    normalized_outer = self.outer_slack[:, k]/1.  # explicit 1 m scale
                    objective += outer_slack_weight*(ca.sum1(normalized_outer)+ca.sumsqr(normalized_outer))
                if self.region_slack is not None:
                    o.subject_to(relative <= ca.DM(self.region['preferred_max'])+self.region_slack[:3, k])
                    o.subject_to(-relative <= -ca.DM(self.region['preferred_min'])+self.region_slack[3:, k])
                    # Same outside stiffness as fixed-reference position loss.
                    position_error = self.region_slack[:, k]/ca.DM([2., 2., 1., 2., 2., 1.])
            velocity_error = (nxt[3:6]-self.refv[:, k+1])/3.
            state_cost = w['position']*ca.sumsqr(position_error)+w['velocity']*ca.sumsqr(velocity_error)+w['image']*ca.sumsqr(image)
            if w['image_area']:
                camera_from_vehicle = ca.DM(camera_mount(tilt)).T @ rotation_rpy(nxt[7], nxt[8], nxt[6]).T @ rotation_rpy(0., 0., self.car_yaw[0, k+1])
                area = ellipsoid_area(xyz, camera_from_vehicle)
                state_cost += w['image_area']*(area/self.area_reference['surrogate']-1.)**2
            objective += (w['terminal'] if k == horizon-1 else 1.)*state_cost
            objective += w['image_motion']*ca.sumsqr((image-previous_image)/dt)
            previous_image = image
            prior = self.last_input if k == 0 else self.U[:, k-1]
            # Changes scaled by 10 m/s^3 and 3 rad/s^2 over one sample.
            change = (u-prior)/ca.DM([10*dt, 10*dt, 10*dt, 3*dt])
            objective += w['acceleration']*ca.sumsqr(u[:3]/3.)+w['yaw_rate']*(u[3]/1.)**2+w['input_change']*ca.sumsqr(change)
            objective += w['slack']*(ca.sum1(self.slack[:, k])+ca.sumsqr(self.slack[:, k]))
        o.minimize(objective)
        # Expand only the inner-loop NLP: identical equations/exact Hessian,
        # substantially cheaper derivative evaluation than nested MX calls.
        solver_options = {'print_time': False}
        if prediction_model == 'inner_loop':
            solver_options['expand'] = True
        ipopt_options = {'print_level': 0, 'max_iter': 250}
        if solver_mu_strategy == 'adaptive':
            ipopt_options['mu_strategy'] = 'adaptive'
        o.solver('ipopt', solver_options, ipopt_options)
        symbol_x, symbol_u = ca.MX.sym('x', self.nx), ca.MX.sym('u', 4)
        self.predict_step = ca.Function('tracking_model_step', [symbol_x, symbol_u], [model_step(symbol_x, symbol_u)])

    def solve(self, drone_state, prediction, attitude_rpy=None, *, body_angular_velocity=None, yaw_reference=None):
        feedback = dict(attitude_rpy=attitude_rpy, body_angular_velocity=body_angular_velocity,
                        yaw_reference=yaw_reference)
        started = time.perf_counter()
        try:
            return self._solve_once(drone_state, prediction, **feedback)
        except SolveFailure as first:
            if (not self.cold_restart_on_failure or first.diagnostics.get('return_status') in
                    ('NonIpopt_Exception_Thrown', 'User_Requested_Stop')):
                raise
            # Keep last_action: it is the actual executed input used by the
            # slew cost. Only discard optimizer guesses, never plant memory.
            names = ('previous', 'previous_region', 'previous_outer', 'previous_braking')
            saved = {name: getattr(self, name) for name in names}
            for name in names:
                setattr(self, name, None)
            try:
                result = self._solve_once(drone_state, prediction, **feedback)
            except SolveFailure as second:
                for name, value in saved.items():
                    setattr(self, name, value)
                second.diagnostics['recovery'] = {'kind': 'one_cold_restart', 'accepted': False,
                                                  'primary_failure': first.diagnostics}
                second.diagnostics['solve_ms'] = 1000*(time.perf_counter()-started)
                raise
            result.diagnostics['recovery'] = {'kind': 'one_cold_restart', 'accepted': True,
                                              'primary_failure': first.diagnostics}
            result.diagnostics['solve_ms'] = 1000*(time.perf_counter()-started)
            return result

    def _solve_once(self, drone_state, prediction, attitude_rpy=None, *, body_angular_velocity=None, yaw_reference=None):
        if len(prediction) != self.n+1 or not np.allclose(np.diff([s.timestamp for s in prediction]), self.dt, rtol=0, atol=1e-8):
            raise ValueError('Require N+1 car predictions at the sampling interval')
        attitude = np.asarray([0., 0., drone_state.yaw] if attitude_rpy is None else attitude_rpy, dtype=float)
        if attitude.shape != (3,) or not np.all(np.isfinite(attitude)): raise ValueError('Require finite roll, pitch, yaw')
        if self.prediction_model == 'double_integrator': attitude = np.array([0., 0., drone_state.yaw])
        initial = np.r_[drone_state.position, drone_state.velocity, drone_state.yaw, attitude[:2]]
        if self.prediction_model == 'inner_loop':
            omega = np.asarray(body_angular_velocity, dtype=float)
            if omega.shape != (3,) or not np.all(np.isfinite(omega)) or yaw_reference is None or not np.isfinite(yaw_reference):
                raise ValueError('Inner-loop prediction requires current body angular velocity and yaw reference')
            initial = np.r_[initial, omega, float(yaw_reference)]
        refp, refv = following_references(prediction, self.d_ref, self.tilt_deg, self.target_height_m)
        o = self.opti
        o.set_value(self.initial, initial)
        o.set_value(self.car, np.array([s.position for s in prediction]).T)
        if self.corners is not None:
            o.set_value(self.corners, np.array([car_box_corners(s.position, s.yaw).ravel() for s in prediction]).T)
        if self.car_yaw is not None:
            o.set_value(self.car_yaw, np.array([s.yaw for s in prediction])[None, :])
        o.set_value(self.refp, refp.T); o.set_value(self.refv, refv.T)
        o.set_value(self.last_input, self.last_action)
        if self.previous is None:
            guess = np.tile(initial[:, None], (1, self.n+1))
            for k in range(self.n): guess[:, k+1] = np.asarray(self.predict_step(guess[:, k], np.zeros(4))).ravel()
            o.set_initial(self.X, guess); o.set_initial(self.U, 0.); o.set_initial(self.slack, 0.)
        else:
            for variable, values in zip((self.X, self.U, self.slack), self.previous):
                o.set_initial(variable, np.hstack([values[:, 1:], values[:, -1:]]))
        if self.region_slack is not None:
            o.set_initial(self.region_slack, 0. if self.previous_region is None else
                          np.hstack([self.previous_region[:, 1:], self.previous_region[:, -1:]]))
        if self.outer_slack is not None:
            o.set_initial(self.outer_slack, 0. if self.previous_outer is None else
                          np.hstack([self.previous_outer[:, 1:], self.previous_outer[:, -1:]]))
        if self.braking_slack is not None:
            o.set_initial(self.braking_slack, 0. if self.previous_braking is None else
                          np.hstack([self.previous_braking[:, 1:], self.previous_braking[:, -1:]]))
        started = time.perf_counter()
        try:
            solution = o.solve(); stats = o.stats()
            states = np.asarray(solution.value(self.X)).reshape(self.nx, self.n+1)
            inputs = np.asarray(solution.value(self.U)).reshape(4, self.n)
            slacks = np.asarray(solution.value(self.slack)).reshape(3, self.n)
            region_slack = None if self.region_slack is None else np.asarray(solution.value(self.region_slack)).reshape(6, self.n)
            outer_slack = None if self.outer_slack is None else np.asarray(solution.value(self.outer_slack)).reshape(6, self.n)
            braking_slack = None if self.braking_slack is None else np.asarray(solution.value(self.braking_slack)).reshape(1, self.n)
            residual = validate_solution(states, inputs, [s for s in (slacks, region_slack, outer_slack, braking_slack) if s is not None], np.asarray(solution.value(o.g)).ravel(),
                                         np.asarray(solution.value(o.lbg)).ravel(), np.asarray(solution.value(o.ubg)).ravel(),
                                         stats.get('success', False), self.tolerance)
        except (RuntimeError, ValueError) as exc:
            try: stats = o.stats()
            except RuntimeError: stats = {}
            raise SolveFailure({'accepted': False, 'reason': str(exc), 'return_status': stats.get('return_status', 'exception'),
                                'solve_ms': 1000*(time.perf_counter()-started)}) from exc
        self.previous = states, inputs, slacks
        self.previous_region = region_slack
        self.previous_outer = outer_slack
        self.previous_braking = braking_slack
        self.last_action = inputs[:, 0].copy()
        return ControlSolution(self.last_action.copy(), states, {
            'accepted': True, 'return_status': stats['return_status'], 'solve_ms': 1000*(time.perf_counter()-started),
            'max_constraint_residual': residual,
            'visibility_target': self.visibility_target,
            'prediction_model': self.prediction_model,
            'solver_mu_strategy': self.solver_mu_strategy,
            'prediction_state_dim': self.nx,
            'prediction_inputs': inputs.tolist() if self.prediction_model == 'inner_loop' else None,
            'following_objective': self.following_objective,
            'outer_constraint_mode': self.outer_constraint_mode,
            'vertical_braking_guard': self.vertical_braking_guard,
            'braking_constraint_mode': self.braking_constraint_mode if self.vertical_braking_guard is not None else None,
            'braking_slack_weight': self.braking_slack_weight if braking_slack is not None else None,
            'prediction_vertical_braking_slack_m': None if braking_slack is None else braking_slack.ravel().tolist(),
            'prediction_vertical_braking_slack_max_m': None if braking_slack is None else float(braking_slack.max()),
            'prediction_min_vertical_braking_margin_m': (None if self.vertical_braking_guard is None else
                float(np.min(np.asarray(vertical_braking_margin(ca.DM(states[2, 1:]), ca.DM(states[5, 1:]), self.vertical_braking_guard))))),
            'outer_slack_weight': self.outer_slack_weight if outer_slack is not None else None,
            'prediction_outer_slack_max_m': None if outer_slack is None else float(outer_slack.max()),
            'prediction_outer_slack_faces_m': None if outer_slack is None else outer_slack.tolist(),
            'image_area_weight': self.weights['image_area'],
            'prediction_region_slack_max_m': None if region_slack is None else float(region_slack.max()),
            'prediction_slack_max': {'distance_normalized': float(slacks[0].max()), 'fov_normalized': float(slacks[1].max()), 'depth_normalized': float(slacks[2].max())}
        })
