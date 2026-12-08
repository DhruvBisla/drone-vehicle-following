"""Fit a local first-order approximation to the illustrative MuJoCo tilt loop.

Run from final_project: .venv/bin/python scripts/identify_attitude.py
This identifies the simulation's chosen inner loop, not real drone parameters.
The original outputs/plant-identification evidence is never overwritten.
"""

import argparse
from datetime import datetime, timezone
import hashlib
import importlib.metadata
import json
from pathlib import Path
import sys
from uuid import uuid4

import numpy as np

from drone_following.mujoco_plant import MuJoCoPlant
from drone_following.state import DroneState

ROOT = Path(__file__).resolve().parents[1]


def source_hashes():
    paths = [Path(__file__), ROOT/'src/drone_following/mujoco_plant.py',
             ROOT/'src/drone_following/state.py', ROOT/'models/tracking_quadrotor.xml',
             ROOT/'uv.lock']
    return {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in paths if path.is_file()}


def identify(amplitude, dt, duration, fit_window, out):
    """NumPy-only fixed-gain least squares over a logarithmic tau grid."""
    steps = round(duration/dt)
    taus = np.geomspace(.005, 1., 10000)
    axes = {}
    for label, acceleration, angle_index, sign in [
        ('pitch_x', [amplitude, 0., 0.], 1, 1.),
        ('roll_y', [0., amplitude, 0.], 0, -1.),
    ]:
        plant = MuJoCoPlant(DroneState([0., 0., 4.], [0., 0., 0.], 0.), control_dt=dt)
        initial_parameters = plant.diagnostics()
        rows = [[0., 0., 0.]]
        for _ in range(steps):
            plant.step(acceleration, 0.)
            diagnostics = plant.diagnostics()
            rows.append([plant.data.time, diagnostics['euler_rpy_rad'][angle_index],
                         diagnostics['last_torque_body_Nm'][angle_index]])
        data = np.asarray(rows)
        times = data[:, 0]
        steady_angle = sign*np.arctan2(amplitude, -plant.model.opt.gravity[2])
        normalized = data[:, 1]/steady_angle
        fit_mask = times <= fit_window + 1e-12
        prediction = 1.-np.exp(-times[fit_mask, None]/taus[None, :])
        mse = np.mean((normalized[fit_mask, None]-prediction)**2, axis=0)
        best_index = int(np.argmin(mse))
        tau = float(taus[best_index])
        fitted = steady_angle*(1.-np.exp(-times/tau))
        np.savetxt(out/f'{label}.csv', np.column_stack([data, fitted]), delimiter=',',
                   header='time_s,actual_angle_rad,actual_torque_Nm,first_order_fit_angle_rad', comments='')
        axes[label] = {
            'tau_s': tau,
            'steady_angle_rad': float(steady_angle),
            'steady_angle_deg': float(np.rad2deg(steady_angle)),
            'normalized_rmse_in_fit_window': float(np.sqrt(mse[best_index])),
            'angle_rmse_rad_in_fit_window': float(np.sqrt(mse[best_index])*abs(steady_angle)),
            'max_abs_angle_error_rad_in_fit_window': float(np.max(np.abs(fitted[fit_mask]-data[fit_mask, 1]))),
            'final_angle_error_rad': float(abs(data[-1, 1]-steady_angle)),
            'grid_boundary_optimum': best_index in (0, len(taus)-1),
            'fit_sample_count': int(np.count_nonzero(fit_mask)),
            'initial_plant_parameters': initial_parameters,
            'final_plant_diagnostics': diagnostics,
            'qualification': 'The plant attitude loop is second-order; a first-order fit does not reproduce its early transient exactly.',
        }
    return axes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, help='New or empty output directory; default is unique under outputs/.')
    parser.add_argument('--amplitude', type=float, default=1., help='Positive single-axis acceleration step in m/s².')
    parser.add_argument('--dt', type=float, default=.002, help='Recorded sample interval in seconds.')
    parser.add_argument('--duration', type=float, default=2., help='Post-step duration in seconds.')
    parser.add_argument('--fit-window', type=float, default=1., help='Fit samples from t=0 through this time in seconds.')
    args = parser.parse_args()
    if any(not np.isfinite(value) or value <= 0 for value in [args.amplitude, args.dt, args.duration, args.fit_window]):
        parser.error('amplitude, dt, duration and fit-window must be finite and positive')
    if args.fit_window > args.duration or args.fit_window < args.dt:
        parser.error('fit-window must lie between dt and duration')
    if not np.isclose(round(args.duration/args.dt)*args.dt, args.duration, rtol=0, atol=1e-10):
        parser.error('duration must be an integer multiple of dt')
    stamp = datetime.now(timezone.utc)
    out = args.output or ROOT/'outputs'/f"attitude-identification-{stamp.strftime('%Y%m%dT%H%M%S%fZ')}-{uuid4().hex[:8]}"
    if out.exists() and (not out.is_dir() or any(out.iterdir())):
        parser.error('Use a new or empty output directory; existing evidence is preserved')
    out.mkdir(parents=True, exist_ok=True)
    hashes = source_hashes()
    summary = {
        'kind': 'local simulation identification, not hardware identification',
        'timestamp_utc': stamp.isoformat(),
        'command_arguments': sys.argv[1:],
        'source_sha256': hashes,
        'packages': {name: importlib.metadata.version(name) for name in ['numpy', 'mujoco']},
        'method': {
            'model': 'theta(t)=theta_final*(1-exp(-t/tau))',
            'steady_gain': 'fixed to signed atan2(acceleration_step, gravity_magnitude)',
            'objective': 'mean squared normalized-angle error over all fit-window samples, including t=0',
            'fit_window_s': [0., args.fit_window],
            'tau_search': {'spacing': 'logarithmic', 'lower_s': .005, 'upper_s': 1., 'points': 10000},
            'optimizer': 'NumPy exhaustive grid minimum; no SciPy or additional fitting dependency',
            'plant_tuning': 'None; constructor defaults retained',
        },
        'conditions': {'initial_position_m': [0., 0., 4.], 'initial_velocity_m_s': [0., 0., 0.],
                       'initial_yaw_rad': 0., 'sample_dt_s': args.dt, 'duration_s': args.duration,
                       'command_step_m_s2': args.amplitude, 'yaw_rate_command_rad_s': 0.},
        'desired_attitude': 'F_des=m*(a_cmd-gravity); align body +z with F_des while preserving commanded Euler yaw using the plant source implementation. At yaw=0, a_x-only gives pitch=atan2(a_x,g), a_y-only gives roll=-atan2(a_y,g).',
    }
    summary['axes'] = identify(args.amplitude, args.dt, args.duration, args.fit_window, out)
    summary['source_unchanged_during_run'] = source_hashes() == hashes
    (out/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    for axis, result in summary['axes'].items():
        print(f"{axis}: tau={result['tau_s']:.9f} s; normalized RMSE={result['normalized_rmse_in_fit_window']:.4%}")
    print(f'Saved: {out}')
    return 0 if summary['source_unchanged_during_run'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
