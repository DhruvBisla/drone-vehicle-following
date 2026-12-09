"""Ground-truth routes used only by the plant/evaluator and explicit oracle."""
import numpy as np
from .team_mpc import generate_car_trajectory


def car_trajectory(total_steps, dt, name='team_route'):
    if name == 'straight':
        t = np.arange(total_steps)*dt
        zeros = np.zeros_like(t)
        return np.column_stack([4*t, zeros, zeros, np.full_like(t, 4.), zeros, zeros, zeros])
    if name == 'team_route':
        p, v, yaw = generate_car_trajectory(total_steps, dt)
        return np.column_stack([p.T, v.T, yaw.T])
    if name == 'smooth_lane_change':
        # Held-out analytic route: forward a_x=.08 m/s²; 6 m lateral excursion,
        # 12 s period, max |a_y|=.8225 m/s². No optimization uses future truth
        # except the separately labeled perfect-lookahead information mode.
        t = np.arange(total_steps)*dt
        w = 2*np.pi/12
        x, y = 4*t+.04*t*t, 3*(1-np.cos(w*t))
        vx, vy = 4+.08*t, 3*w*np.sin(w*t)
        zeros = np.zeros_like(t)
        return np.column_stack([x, y, zeros, vx, vy, zeros, np.arctan2(vy, vx)])
    raise ValueError(f'Unknown scenario: {name}')
