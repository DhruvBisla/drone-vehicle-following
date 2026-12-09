"""Exact zero-order-hold double integrator with independent yaw-rate input."""

import numpy as np
from .state import DroneState, vector3


def step(state: DroneState, acceleration, yaw_rate: float, dt: float) -> DroneState:
    """Acceleration is net world acceleration, with gravity already compensated.

    Roll/pitch, actuator dynamics and drag are omitted. This is the intended
    initial prediction model, not a complete quadrotor plant.
    """
    if not np.isfinite(dt) or dt <= 0 or not np.isfinite(yaw_rate):
        raise ValueError("Require finite dt > 0 and finite yaw rate.")
    a = vector3(acceleration)
    return DroneState(
        state.position + dt * state.velocity + 0.5 * dt**2 * a,
        state.velocity + dt * a,
        state.yaw + dt * yaw_rate,
    )
