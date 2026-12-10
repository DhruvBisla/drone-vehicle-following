"""Prescribed lane-change route, accessible only to simulation/evaluation."""
import numpy as np
from .state import CarState


def car_state(time):
    if not np.isfinite(time) or time < 0:
        raise ValueError('Time must be finite and nonnegative')
    w = 2*np.pi/12
    position = [4*time+.04*time*time, 3*(1-np.cos(w*time)), 0.]
    velocity = [4+.08*time, 3*w*np.sin(w*time), 0.]
    return CarState(float(time), position, velocity, np.arctan2(velocity[1], velocity[0]))
