"""Causal constant-turn-rate forecasts from current car-state observations."""
from dataclasses import dataclass

import numpy as np

from .state import CarState


@dataclass(frozen=True)
class Forecast:
    times: np.ndarray
    positions: np.ndarray
    velocities: np.ndarray
    headings: np.ndarray
    yaw_rate: float

    def __post_init__(self):
        n = len(self.times)
        for key, shape in [('times', (n,)), ('positions', (n, 3)),
                           ('velocities', (n, 3)), ('headings', (n,))]:
            value = np.array(getattr(self, key), dtype=float, copy=True)
            if value.shape != shape or not np.isfinite(value).all():
                raise ValueError(f'Invalid forecast {key}')
            value.flags.writeable = False
            object.__setattr__(self, key, value)
        if n < 2 or np.any(np.diff(self.times) <= 0) or not np.isfinite(self.yaw_rate):
            raise ValueError('Require increasing timestamps and finite turn rate')


def constant_turn_rate(state, yaw_rate, horizon, dt):
    if type(horizon) is not int or horizon < 1 or not np.isfinite(dt) or dt <= 0 or not np.isfinite(yaw_rate):
        raise ValueError('Invalid forecast horizon, interval, or turn rate')
    tau = np.arange(horizon+1)*dt
    angle = yaw_rate*tau
    sine_integral = tau*np.sinc(angle/np.pi)
    cosine_integral = .5*yaw_rate*tau**2*np.sinc(angle/(2*np.pi))**2
    vx, vy, vz = state.velocity
    displacement = np.column_stack([sine_integral*vx-cosine_integral*vy,
                                    cosine_integral*vx+sine_integral*vy, tau*vz])
    c, s = np.cos(angle), np.sin(angle)
    velocity = np.column_stack([c*vx-s*vy, s*vx+c*vy, np.full(len(tau), vz)])
    return Forecast(state.timestamp+tau, state.position+displacement, velocity,
                    state.yaw+angle, float(yaw_rate))


class TargetPredictor:
    def __init__(self, horizon, dt):
        self.horizon, self.dt, self.previous = horizon, dt, None

    def predict(self, current: CarState):
        rate = 0.
        if self.previous is not None:
            elapsed = current.timestamp-self.previous.timestamp
            if elapsed <= 0:
                raise ValueError('Observations must have increasing timestamps')
            delta = current.yaw-self.previous.yaw
            rate = np.arctan2(np.sin(delta), np.cos(delta))/elapsed
        forecast = constant_turn_rate(current, rate, self.horizon, self.dt)
        self.previous = current
        return forecast
