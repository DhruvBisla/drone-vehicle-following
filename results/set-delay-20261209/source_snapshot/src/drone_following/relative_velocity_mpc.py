"""Opt-in car-frame relative-rate objective; frozen dynamics/constraints retained.

For planar target rotation, e_v = v_d-v_c-omega*J*(p_d-p_c_center).
Its norm equals the car-frame relative-position rate norm. It vanishes at
any relative equilibrium, so it does not select a fixed offset. All sampled
forecast quantities are timestamp-aligned, including the terminal stage.
"""
import casadi as ca
import numpy as np
from .tracking_mpc import TrackingMPCController


def forecast_motion(prediction):
    times = np.asarray([s.timestamp for s in prediction], dtype=float)
    velocity = np.asarray([s.velocity for s in prediction], dtype=float)
    yaw = np.asarray([s.yaw for s in prediction], dtype=float)
    if (len(times) < 2 or np.any(np.diff(times) <= 0) or
            velocity.shape != (len(times), 3) or
            not np.all(np.isfinite(np.r_[times, velocity.ravel(), yaw]))):
        raise ValueError('Require finite, strictly increasing forecast samples')
    # Wrapped increments avoid a +/-pi discontinuity. CTRV packets have one
    # constant rate; endpoint one-sided differences recover that same rate.
    unwrapped = yaw[0] + np.r_[0., np.cumsum(np.arctan2(np.sin(np.diff(yaw)), np.cos(np.diff(yaw))))]
    rate = np.gradient(unwrapped, times, edge_order=1)
    if np.all(yaw == yaw[0]):
        rate[:] = 0.
    return times, velocity, rate


def relative_velocity_residual(position, velocity, car_center, car_velocity, yaw_rate):
    delta = np.asarray(position)-np.asarray(car_center)
    cross = np.stack([-delta[..., 1], delta[..., 0], np.zeros_like(delta[..., 0])], axis=-1)
    return np.asarray(velocity)-np.asarray(car_velocity)-np.asarray(yaw_rate)[..., None]*cross


class RelativeVelocityMPCController(TrackingMPCController):
    def __init__(self, *args, relative_velocity_regularizer=False, **kwargs):
        if not isinstance(relative_velocity_regularizer, bool):
            raise ValueError('relative_velocity_regularizer must be boolean')
        super().__init__(*args, **kwargs)
        self.relative_velocity_regularizer = relative_velocity_regularizer
        self.original_objective = self.opti.f
        if relative_velocity_regularizer:
            self.forecast_velocity = self.opti.parameter(3, self.n+1)
            self.forecast_yaw_rate = self.opti.parameter(1, self.n+1)
            columns = []
            for j in range(self.n+1):
                delta = self.X[:3, j]-self.car[:, j]-ca.DM([0., 0., self.target_height_m])
                columns.append(self.forecast_velocity[:, j] + self.forecast_yaw_rate[0, j]*ca.vertcat(-delta[1], delta[0], 0.))
            self.effective_velocity = ca.horzcat(*columns)
            self.opti.minimize(ca.substitute([self.opti.f], [self.refv], [self.effective_velocity])[0])

    def _solve_once(self, drone_state, prediction, attitude_rpy=None, **feedback):
        if self.relative_velocity_regularizer:
            times, velocity, rate = forecast_motion(prediction)
            self.opti.set_value(self.forecast_velocity, velocity.T)
            self.opti.set_value(self.forecast_yaw_rate, rate[None, :])
        result = super()._solve_once(drone_state, prediction, attitude_rpy, **feedback)
        if self.relative_velocity_regularizer:
            center = np.asarray([s.position for s in prediction])+[0., 0., self.target_height_m]
            states = self.previous[0].T
            result.diagnostics.update(
                relative_velocity_regularizer=True,
                objective_value=float(self.opti.debug.value(self.opti.f)),
                relative_velocity_times_s=times.tolist(),
                relative_forecast_velocity_mps=velocity.tolist(),
                relative_forecast_yaw_rate_rad_s=rate.tolist(),
                prediction_relative_velocity_residual_mps=relative_velocity_residual(states[:, :3], states[:, 3:6], center, velocity, rate).tolist(),
                prediction_common_slack=self.previous[2].tolist(),
                prediction_region_slack_faces_m=None if self.previous_region is None else self.previous_region.tolist())
        return result
