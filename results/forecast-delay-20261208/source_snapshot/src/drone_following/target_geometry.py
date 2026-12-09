"""Illustrative vehicle box anchored at the existing ground-reference point.

Dimensions match the archived evaluator: 4 x 1.8 x 1.5 m, not a calibrated car.
The center is 0.75 m above the reference; no reference-point shift is applied.
"""
import numpy as np


def car_box_corners(position, yaw):
    """Return eight world corners, using only the supplied position and heading."""
    position = np.asarray(position, dtype=float)
    if position.shape != (3,) or not np.all(np.isfinite(position)) or not np.isfinite(yaw):
        raise ValueError('Require a finite position and heading')
    c, s = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    local = np.array([[x, y, z] for x in (-2., 2.) for y in (-.9, .9) for z in (0., 1.5)])
    return local @ rotation.T + position
