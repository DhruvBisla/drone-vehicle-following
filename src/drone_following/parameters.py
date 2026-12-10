"""Shared physical constants and the runtime configuration."""
import json
from pathlib import Path

import numpy as np


PHYSICS = dict(mass=1., inertia=(.02, .02, .04), max_thrust=25.,
               max_torque=(.8, .8, .3), attitude_kp=(2., 2., 1.),
               attitude_kd=(.35, .35, .25))
GRAVITY = 9.81
TORQUE_SMOOTHING = .001
PREDICTOR_SUBSTEPS = 5
PHYSICS_DT = .002
CAR_SIZE = np.array([4., 1.8, 1.5])
CONTROL_LIMITS = np.array([6., 6., 6., 2.])


def resource_path(name):
    """Find package data in an installed wheel or editable source checkout."""
    packaged = Path(__file__).parent / 'data' / name
    if packaged.is_file():
        return packaged
    folder = 'models' if name.endswith('.xml') else 'configs'
    return Path(__file__).resolve().parents[2] / folder / name


def load_config(path=None):
    cfg = json.loads(Path(path or resource_path('default.json')).read_text())
    expected = {'dt', 'horizon', 'duration_s', 'constraint_tolerance', 'camera',
                'region', 'weights', 'max_speed_mps', 'max_tilt_deg',
                'min_altitude_m', 'min_depth_m'}
    if set(cfg) != expected:
        raise ValueError(f'Configuration keys must be {sorted(expected)}')
    if type(cfg['horizon']) is not int or cfg['horizon'] < 2:
        raise ValueError('horizon must be an integer >= 2')
    for key in expected - {'horizon', 'camera', 'region', 'weights'}:
        if isinstance(cfg[key], bool) or not np.isfinite(cfg[key]) or cfg[key] <= 0:
            raise ValueError(f'{key} must be positive and finite')
    if cfg['dt'] != .1:
        raise ValueError('The controller uses a 0.1 s sample interval')
    if not np.isclose(cfg['duration_s']/cfg['dt'], round(cfg['duration_s']/cfg['dt'])):
        raise ValueError('duration_s must be a multiple of dt')
    if not 0 < cfg['max_tilt_deg'] < 80:
        raise ValueError('max_tilt_deg must be in (0, 80)')
    camera = cfg['camera']
    if set(camera) != {'tilt_deg', 'fov_h_deg', 'fov_v_deg'}:
        raise ValueError('Invalid camera configuration')
    if not (0 < camera['tilt_deg'] < 90 and 0 < camera['fov_h_deg'] < 180
            and 0 < camera['fov_v_deg'] < 180):
        raise ValueError('Invalid camera angles')
    region = cfg['region']
    if set(region) != {'preferred_min', 'preferred_max', 'outer_min', 'outer_max'}:
        raise ValueError('Invalid region configuration')
    lo, hi, outer_lo, outer_hi = [np.asarray(region[k], dtype=float) for k in
                                 ('preferred_min', 'preferred_max', 'outer_min', 'outer_max')]
    if any(v.shape != (3,) or not np.all(np.isfinite(v)) for v in (lo, hi, outer_lo, outer_hi)):
        raise ValueError('Region bounds must be finite three-vectors')
    if not (np.all(outer_lo < lo) and np.all(lo < hi) and np.all(hi < outer_hi)):
        raise ValueError('Preferred bounds must lie inside outer bounds')
    weights = cfg['weights']
    if set(weights) != {'preferred', 'outer', 'center', 'area', 'velocity', 'effort', 'change'}:
        raise ValueError('Invalid objective weights')
    if any(isinstance(w, bool) or not np.isfinite(w) or w <= 0 for w in weights.values()):
        raise ValueError('Objective weights must be positive and finite')
    return cfg
