"""Ideal current-state sharing, not a wireless protocol or future-state oracle."""

from dataclasses import dataclass
import numpy as np
from .state import CarState


@dataclass(frozen=True)
class StatePacket:
    state: CarState
    received_at: float
    frame_id: str = "world_z_up"


def transmit_current_state(state: CarState) -> StatePacket:
    """Return a snapshot with zero delay/no noise/no loss; no simulator handle."""
    snapshot = CarState(state.timestamp, state.position, state.velocity, state.yaw)
    return StatePacket(snapshot, received_at=state.timestamp)


def predict_constant_velocity(packet: StatePacket, horizon: int, dt: float):
    """Return N+1 predicted states from the received snapshot alone.

    Prediction assumes constant world-frame velocity and constant heading;
    it does not require the actual vehicle to follow that prediction.
    """
    if packet.frame_id != "world_z_up":
        raise ValueError("Convert packet to the shared world frame first.")
    if not isinstance(horizon, int) or horizon < 0 or not np.isfinite(dt) or dt <= 0:
        raise ValueError("Require a nonnegative integer horizon and finite dt > 0.")
    current = packet.state
    return tuple(
        CarState(current.timestamp + k * dt,
                 current.position + k * dt * current.velocity,
                 current.velocity, current.yaw)
        for k in range(horizon + 1)
    )
