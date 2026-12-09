"""Read saved yaw-reference, body-rate and saturation evidence without simulation.

Prints JSON to stdout. No project files, logged states or source are modified.
Post-action plant rows are aligned to actual sample k+1, never sample k.
Associations in these saved trajectories do not identify a cause of failure.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def correlation(a, b):
    return (float(np.corrcoef(a, b)[0, 1])
            if len(a) > 2 and np.std(a) > 1e-12 and np.std(b) > 1e-12 else None)


def diagnose(directory, name, tail_seconds):
    files = [directory/'summary.json', directory/f'{name}.npz', directory/f'{name}-diagnostics.json']
    manifest = json.loads(files[0].read_text())
    cfg = manifest['config']
    logs = json.loads(files[2].read_text())
    with np.load(files[1], allow_pickle=False) as saved:
        actual, predictions, inputs, attitude = [saved[key].copy() for key in
                                                ('drone', 'drone_predictions', 'inputs', 'euler_rpy_rad')]
    count, dt = len(inputs), cfg['dt']
    accepted = [row for row in logs if row['solver'].get('accepted')]
    if not count or len(accepted) != count or len(actual) != count+1:
        raise ValueError(f'{directory}: no commands or inconsistent accepted sample counts')
    if any(row['step'] != k or abs(row['plant']['simulation_time_s']-(k+1)*dt) > 1e-8
           for k, row in enumerate(accepted)):
        raise ValueError(f'{directory}: post-action plant timestamps do not match sample k+1')
    initial_yaw = cfg['initial_state'][6]
    yawref = np.r_[initial_yaw, [row['plant']['yaw_reference_rad'] for row in accepted]]
    omega = np.vstack([np.zeros(3), [row['plant']['angular_velocity_body_rad_s'] for row in accepted]])
    physics = np.r_[0, [row['plant']['physics_steps'] for row in accepted]]
    saturated = np.vstack([np.zeros(3, dtype=int), [row['plant']['torque_saturation_axis_steps'] for row in accepted]])
    saturated_any = np.r_[0, [row['plant']['torque_saturation_steps'] for row in accepted]]
    requested = np.asarray([row['plant']['last_requested_torque_body_Nm'] for row in accepted])
    applied = np.asarray([row['plant']['last_torque_body_Nm'] for row in accepted])
    limits = np.asarray(accepted[0]['plant']['torque_upper_body_Nm'])
    increments, saturation_increments = np.diff(physics), np.diff(saturated, axis=0)
    if np.any(increments <= 0) or np.any(saturation_increments < 0):
        raise ValueError(f'{directory}: nonmonotone physics/saturation counters')
    yaw_gap = yawref-actual[:, 6]
    yaw_error = actual[1:, 6]-predictions[:, 6, 1]
    vz_error = actual[1:, 5]-predictions[:, 5, 1]
    yaw_integral = initial_yaw+np.r_[0., dt*np.cumsum(inputs[:, 3])]
    start = max(0, count-int(np.ceil(tail_seconds/dt)))
    tail_physics = int(physics[-1]-physics[start])
    tail_axis = saturated[-1]-saturated[start]
    yawdot = (np.sin(attitude[:, 0])*omega[:, 1]+np.cos(attitude[:, 0])*omega[:, 2])/np.cos(attitude[:, 1])
    tail = []
    for k in range(start, count):
        tail.append({'time_s': (k+1)*dt, 'actual_yaw_rad': float(actual[k+1, 6]),
                     'yaw_reference_rad': float(yawref[k+1]), 'yaw_reference_minus_actual_rad': float(yaw_gap[k+1]),
                     'command_yaw_rate_rad_s': float(inputs[k, 3]),
                     'omega_body_rad_s': omega[k+1].tolist(),
                     'instantaneous_euler_yaw_rate_rad_s': float(yawdot[k+1]),
                     'one_step_actual_minus_predicted_yaw_rad': float(yaw_error[k]),
                     'one_step_actual_minus_predicted_vz_mps': float(vz_error[k]),
                     'torque_saturation_physics_fraction_by_axis': (saturation_increments[k]/increments[k]).tolist(),
                     'last_substep_requested_torque_body_Nm': requested[k].tolist(),
                     'last_substep_applied_torque_body_Nm': applied[k].tolist()})
    return {'directory': str(directory), 'name': name, 'executed_steps': count, 'duration_s': count*dt,
            'input_sha256': {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
            'yaw_reference_integral_max_discrepancy_rad': float(np.max(np.abs(yawref-yaw_integral))),
            'final_yaw_reference_minus_actual_rad': float(yaw_gap[-1]),
            'maximum_abs_yaw_reference_minus_actual_rad': float(np.max(np.abs(yaw_gap))),
            'final_omega_body_rad_s': omega[-1].tolist(),
            'final_instantaneous_euler_yaw_rate_rad_s': float(yawdot[-1]),
            'one_step_yaw_error_rmse_rad': float(np.sqrt(np.mean(yaw_error*yaw_error))),
            'tail_start_s': start*dt, 'tail_duration_s': (count-start)*dt,
            'tail_one_step_yaw_error_rmse_rad': float(np.sqrt(np.mean(yaw_error[start:]**2))),
            'tail_maximum_abs_vz_prediction_error_mps': float(np.max(np.abs(vz_error[start:]))),
            'tail_maximum_omega_norm_rad_s': float(np.linalg.norm(omega[start:], axis=1).max()),
            'tail_torque_saturation_fraction_by_axis': (tail_axis/tail_physics).tolist(),
            'tail_any_torque_saturation_fraction': float((saturated_any[-1]-saturated_any[start])/tail_physics),
            'tail_maximum_last_substep_requested_torque_limit_ratio_by_axis': (np.abs(requested[start:])/limits).max(axis=0).tolist(),
            'tail_correlation_abs_yaw_prediction_error_with_abs_prior_yaw_memory_gap': correlation(np.abs(yaw_error[start:]), np.abs(yaw_gap[start:-1])),
            'tail_correlation_abs_yaw_prediction_error_with_prior_omega_norm': correlation(np.abs(yaw_error[start:]), np.linalg.norm(omega[start:-1], axis=1)),
            'tail_samples': tail}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', type=Path, nargs='+')
    parser.add_argument('--name', default='framing_region--mujoco_rigid_body--current_state_cv')
    parser.add_argument('--tail-seconds', type=float, default=3.)
    args = parser.parse_args()
    if not np.isfinite(args.tail_seconds) or args.tail_seconds <= 0:
        parser.error('tail-seconds must be finite and positive')
    report = {'kind': 'Read-only yaw-memory observations from saved trajectories',
              'diagnostic_source_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              'runs': [diagnose(p, args.name, args.tail_seconds) for p in args.directories],
              'scope': ['Body omega_z is not generally Euler yaw rate when tilted.',
                        'The yaw reference integrates commands continuously; it is not reset to realized yaw.',
                        'Torque saturation counters cover every physics substep; last torque values cover only the last substep.',
                        'Correlations and coincident saturation are observations, not proof of a failure cause.',
                        'No controller, optimizer, plant reintegration or alternate intervention is executed.']}
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
