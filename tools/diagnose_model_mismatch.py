"""Compare saved accepted stage-1 predictions with the next MuJoCo state.

Read-only with respect to simulation evidence. No optimization or dynamics are
rerun. A new JSON output path is required so prior diagnoses are preserved.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import io
import json
from pathlib import Path

import numpy as np


POLICIES = ('hard', 'soft', 'soft_braking', 'soft_braking_penalty')
NAME = 'framing_region--mujoco_rigid_body--current_state_cv'
STATE_FIELDS = ('x', 'y', 'z', 'vx', 'vy', 'vz', 'yaw', 'roll', 'pitch')
STATE_UNITS = ('m', 'm', 'm', 'm/s', 'm/s', 'm/s', 'rad', 'rad', 'rad')
COMMAND_FIELDS = ('ax_world_mps2', 'ay_world_mps2', 'az_world_mps2', 'yaw_rate_radps')
PLANT_PARAMETERS = ('mass_kg', 'inertia_kg_m2', 'control_dt_s', 'physics_dt_s',
                    'gravity_world_m_s2', 'thrust_limits_N', 'torque_limits_Nm',
                    'attitude_kp_Nm', 'attitude_kd_Nm_s')


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def state_error(actual, predicted):
    """Actual minus predicted; only yaw uses the principal angular difference."""
    error = np.asarray(actual) - np.asarray(predicted)
    error = error.copy()
    error[..., 6] = np.arctan2(np.sin(error[..., 6]), np.cos(error[..., 6]))
    return error


def fields(values, names=STATE_FIELDS):
    return {name: float(value) for name, value in zip(names, values)}


def metrics(error, dt):
    result = {}
    for i, (name, unit) in enumerate(zip(STATE_FIELDS, STATE_UNITS)):
        values = error[:, i]
        peak = int(np.argmax(np.abs(values)))
        entry = {'unit': unit, 'rmse': float(np.sqrt(np.mean(values**2))),
                 'mean_signed_error': float(np.mean(values)),
                 'max_abs_error': float(abs(values[peak])),
                 'signed_error_at_max_abs': float(values[peak]),
                 'peak_command_step': peak, 'peak_next_state_time_s': (peak+1)*dt}
        if unit == 'rad':
            entry.update(rmse_deg=float(np.rad2deg(entry['rmse'])),
                         max_abs_error_deg=float(np.rad2deg(entry['max_abs_error'])))
        result[name] = entry
    return result


def load_case(study, policy):
    directory = study/policy/'team_route'
    paths = {'manifest': directory/'summary.json', 'arrays': directory/f'{NAME}.npz',
             'diagnostics': directory/f'{NAME}-diagnostics.json'}
    contents = {key: path.read_bytes() for key, path in paths.items()}
    manifest = json.loads(contents['manifest'])
    matches = [r for r in manifest['results'] if
               '--'.join(r[k] for k in ('controller', 'plant', 'information_mode')) == NAME]
    require(len(matches) == 1, f'{policy}: require exactly one matching run')
    run, config = matches[0], manifest['config']
    logs = json.loads(contents['diagnostics'])
    with np.load(io.BytesIO(contents['arrays']), allow_pickle=False) as saved:
        arrays = {k: saved[k].copy() for k in
                  ('drone', 'euler_rpy_rad', 'drone_predictions', 'inputs')}
    commands, predictions = arrays['inputs'], arrays['drone_predictions']
    count, dt = len(commands), float(config['dt'])
    require(count > 0 and np.isfinite(dt) and dt > 0, f'{policy}: empty run or invalid dt')
    require(commands.shape == (count, 4), f'{policy}: command dimensions')
    require(arrays['drone'].shape == (count+1, 7), f'{policy}: realized state dimensions')
    require(arrays['euler_rpy_rad'].shape == (count+1, 3), f'{policy}: attitude dimensions')
    require(predictions.shape == (count, 9, config['horizon']+1), f'{policy}: prediction dimensions')
    require(all(np.isfinite(a).all() for a in arrays.values()), f'{policy}: nonfinite evidence')
    require(len(logs) == count + int(not run['completed']), f'{policy}: accepted/failed log count')
    for k, log in enumerate(logs[:count]):
        require(log['solver']['accepted'] is True, f'{policy}: unaccepted command at {k}')
        require(log['step'] == k and abs(log['time_s']-k*dt) < 1e-9,
                f'{policy}: log time alignment at {k}')
    if not run['completed']:
        require(logs[-1]['solver']['accepted'] is False and logs[-1]['step'] == count,
                f'{policy}: terminal failure alignment')
    actual = np.column_stack([arrays['drone'], arrays['euler_rpy_rad'][:, :2]])
    stage_zero_error = state_error(actual[:-1], predictions[:, :, 0])
    alignment_error = float(np.max(np.abs(stage_zero_error)))
    require(alignment_error <= config['constraint_tolerance'],
            f'{policy}: prediction stage 0 does not match realized state ({alignment_error})')
    next_prediction = predictions[:, :, 1]
    errors = state_error(actual[1:], next_prediction)
    return {'policy': policy, 'run': run, 'config': config, 'logs': logs,
            'actual': actual, 'predicted': next_prediction, 'commands': commands,
            'errors': errors, 'count': count, 'dt': dt,
            'stage_zero_max_abs_error': alignment_error,
            'plant_parameters': {k: logs[0]['plant'][k] for k in PLANT_PARAMETERS},
            'provenance': {k: {'path': str(p.relative_to(study)), 'sha256': hashlib.sha256(contents[k]).hexdigest()}
                           for k, p in paths.items()},
            'recorded_source_sha256': manifest['source_sha256']}


def transition(case, k):
    return {'command_step': k, 'command_time_s': k*case['dt'],
            'next_state_time_s': (k+1)*case['dt'],
            'state_before': fields(case['actual'][k]),
            'accepted_command': fields(case['commands'][k], COMMAND_FIELDS),
            'predicted_next_state': fields(case['predicted'][k]),
            'actual_next_state': fields(case['actual'][k+1]),
            'actual_minus_predicted': fields(case['errors'][k])}


def diagnose(study, tail_steps):
    cases = [load_case(study, policy) for policy in POLICIES]
    dt = cases[0]['dt']
    require(all(c['dt'] == dt for c in cases), 'Different control sample intervals')
    shared = min(c['count'] for c in cases)
    common = {}
    for key in ('tracking_mpc', 'initial_state', 'mpc', 'communication'):
        values = [c['config'][key] for c in cases]
        common[key] = {'identical_across_policies': all(v == values[0] for v in values),
                       'first_policy_value': values[0]}
    common['recorded_plant_parameters'] = {
        'identical_across_policies': all(c['plant_parameters'] == cases[0]['plant_parameters'] for c in cases),
        'first_policy_value': cases[0]['plant_parameters']}
    reports = []
    for case in cases:
        count = case['count']
        reports.append({
            'policy': case['policy'], 'completed': case['run']['completed'],
            'accepted_transition_count': count,
            'command_step_range_inclusive': [0, count-1],
            'command_time_range_s': [0., (count-1)*dt],
            'next_state_time_range_s': [dt, count*dt],
            'terminal_return_status': case['logs'][-1]['solver'].get('return_status'),
            'stage_zero_alignment_max_abs_error_mixed_units': case['stage_zero_max_abs_error'],
            'full_observed_metrics': metrics(case['errors'], dt),
            'common_prefix_metrics': metrics(case['errors'][:shared], dt),
            'final_transitions': [transition(case, k) for k in range(max(0, count-tail_steps), count)],
            'maximum_abs_vz_error_transition': transition(case, int(np.argmax(abs(case['errors'][:, 5])))),
            'framing_policy_config': case['config']['framing_mpc'],
            'input_artifacts': case['provenance'],
            'recorded_source_sha256': case['recorded_source_sha256'],
        })
    return {
        'kind': 'Saved accepted one-step prediction versus realized MuJoCo state diagnosis',
        'generated_at_utc': datetime.now(timezone.utc).isoformat(),
        'script_sha256': digest(Path(__file__)), 'route': 'team_route', 'run_name': NAME,
        'control_dt_s': dt, 'tail_transition_count_requested': tail_steps,
        'error_convention': 'Realized state at k+1 minus accepted prediction stage 1 at k; yaw difference is atan2(sin(delta),cos(delta)). Roll/pitch are Euler angle differences in radians.',
        'state_layout': dict(zip(STATE_FIELDS, STATE_UNITS)),
        'common_prefix': {'accepted_transitions': shared, 'next_state_time_range_s': [dt, shared*dt],
                          'limitation': 'Equal observation times, but different closed-loop states and commands; not identical-state model trials.'},
        'shared_configuration_checks': common,
        'limitations': [
            'No optimization, rejected iterate, fallback command, or plant reintegration is used.',
            'These are descriptive one-step residuals along four different closed-loop trajectories; duration differs outside the common prefix.',
            'Residuals do not causally distinguish attitude lag, yaw response, thrust projection, saturation, integration effects, or numerical constraint residuals.',
            'Larger errors do not alone prove global infeasibility or identify the cause of an NLP stop.',
            'Use held-out command/attitude trajectories to calibrate and validate the reduced prediction model before adding further guard variants.',
        ],
        'policies': reports,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('study_directory', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--tail-steps', type=int, default=5)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Use a new output path to preserve prior evidence')
    if args.tail_steps < 1:
        parser.error('--tail-steps must be positive')
    report = diagnose(args.study_directory.resolve(), args.tail_steps)
    with args.output.open('x') as stream:
        stream.write(json.dumps(report, indent=2, allow_nan=False)+'\n')
    for row in report['policies']:
        m = row['full_observed_metrics']
        print(json.dumps({'policy': row['policy'], 'accepted_transitions': row['accepted_transition_count'],
                          'z_rmse_m': m['z']['rmse'], 'vz_rmse_mps': m['vz']['rmse'],
                          'vz_max_abs_mps': m['vz']['max_abs_error'],
                          'yaw_rmse_deg': m['yaw']['rmse_deg'],
                          'roll_rmse_deg': m['roll']['rmse_deg'], 'pitch_rmse_deg': m['pitch']['rmse_deg']}))
    print(f'Saved {args.output}')


if __name__ == '__main__':
    main()
