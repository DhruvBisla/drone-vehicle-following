"""SI state contracts: shared, fixed, right-handed world frame with z upward.

Car position is a chosen ground-plane reference point. Yaw is measured from
world +x toward +y. Body axes are forward, left, up. Angles are in radians.
"""

from dataclasses import dataclass
import numpy as np
from numpy.typing import NDArray


def vector3(value) -> NDArray[np.float64]:
    result = np.array(value, dtype=float, copy=True)
    if result.shape != (3,) or not np.all(np.isfinite(result)):
        raise ValueError("Expected a finite three-vector.")
    result.flags.writeable = False
    return result


@dataclass(frozen=True)
class CarState:
    timestamp: float
    position: NDArray[np.float64]
    velocity: NDArray[np.float64]
    yaw: float

    def __post_init__(self):
        if not np.isfinite(self.timestamp) or not np.isfinite(self.yaw):
            raise ValueError("Timestamp and yaw must be finite.")
        object.__setattr__(self, "position", vector3(self.position))
        object.__setattr__(self, "velocity", vector3(self.velocity))


@dataclass(frozen=True)
class DroneState:
    position: NDArray[np.float64]
    velocity: NDArray[np.float64]
    yaw: float

    def __post_init__(self):
        if not np.isfinite(self.yaw):
            raise ValueError("Yaw must be finite.")
        object.__setattr__(self, "position", vector3(self.position))
        object.__setattr__(self, "velocity", vector3(self.velocity))
