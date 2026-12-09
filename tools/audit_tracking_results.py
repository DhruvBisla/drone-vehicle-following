"""Independently audit saved tracking evidence and reintegrate recorded controls.

Usage: .venv/bin/python tools/audit_tracking_results.py outputs/completed-run
No optimizer is rerun. This audits illustrative numerical physics, not hardware.
Recorded metric recomputation and action reintegration are distinct from pose
replay. Missing runs, inconsistent logs, changed source hashes, or failed numeric
comparisons produce a nonzero exit status. Correctly disclosed partial failures
do not fail data integrity checks, but are never labeled full-run successes.
"""

import argparse
from datetime import datetime, timezone
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np

from drone_following.mujoco_plant import MuJoCoPlant
from drone_following.state import CarState, DroneState

ROOT = Path(__file__).resolve().parents[1]
SELECTED = 'camera_tracking--mujoco_rigid_body--current_state_cv'


class Check:
    def __init__(self):
        self.errors = []
        self.count = 0

    def require(self, condition, message):
        self.count += 1
        if not condition:
            self.errors.append(message)

    def close(self, actual, expected, message, atol=1e-9, equal_nan=False):
        self.require(np.shape(actual) == np.shape(expected) and
                     np.allclose(actual, expected, rtol=1e-9, atol=atol, equal_nan=equal_nan), message)


def rms(values):
    values = np.asarray(values)
    return float(np.sqrt(np.mean(values**2))) if values.size else None


def name_for(result):
    return '--'.join(result[key] for key in ('controller', 'plant', 'information_mode'))


def rotation_from_quaternion(quaternions):
    w, x, y, z = np.asarray(quaternions).T
    return np.stack([
        1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w),
        2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w),
        2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y),
    ], axis=-1).reshape(-1, 3, 3)


def project_arrays(drone, points, quaternion, tilt_deg):
    rotation = rotation_from_quaternion(quaternion)
    body = np.einsum('nji,nj->ni', rotation, points-drone[:, :3])
    tilt = np.deg2rad(tilt_deg)
    optical = np.column_stack([-body[:, 1], -np.sin(tilt)*body[:, 0]-np.cos(tilt)*body[:, 2],
                               np.cos(tilt)*body[:, 0]-np.sin(tilt)*body[:, 2]])
    uv = np.full((len(drone), 2), np.nan)
    valid = optical[:, 2] > 1e-8
    uv[valid] = optical[valid, :2]/optical[valid, 2, None]
    return uv, optical[:, 2]


def recompute_metrics(arrays, cfg, samples=None):
    sl = slice(None, samples)
    drone, car = arrays['drone'][sl], arrays['car'][sl]
    uv, depth = arrays['image_uv'][sl], arrays['optical_depth'][sl]
    distance = np.linalg.norm(drone[:, :3]-car[:, :3], axis=1)
    speed = np.linalg.norm(drone[:, 3:6], axis=1)
    valid = depth > 1e-6
    fov = np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'], cfg['mpc']['fov_v_deg']])/2)
    visible = valid & np.all(np.abs(uv) <= fov, axis=1)
    corner_visible = (arrays['car_corner_depth'][sl] > 1e-6) & np.all(np.abs(arrays['car_corner_uv'][sl]) <= fov, axis=2)
    tilt = np.deg2rad(cfg['mpc']['cam_tilt_deg'])
    h, d = cfg['mpc']['d_ref']*np.sin(tilt), cfg['mpc']['d_ref']*np.cos(tilt)
    reference = car[:, :3]+np.column_stack([-d*np.cos(car[:, 6]), -d*np.sin(car[:, 6]), np.full(len(car), h)])
    return {
        'standoff_rmse_m': rms(distance-cfg['mpc']['d_ref']),
        'following_offset_rmse_m': rms(np.linalg.norm(drone[:, :3]-reference, axis=1)),
        'minimum_distance_m': float(distance.min()),
        'distance_violation_fraction': float(np.mean(distance < cfg['mpc']['d_min']-1e-5)),
        'minimum_altitude_m': float(drone[:, 2].min()),
        'altitude_violation_fraction': float(np.mean(drone[:, 2] < 2.-1e-5)),
        'max_realized_speed_mps': float(speed.max()),
        'speed_above_candidate_limit_fraction': float(np.mean(speed > cfg.get('tracking_mpc', {}).get('max_speed_mps', 15.)+1e-5)),
        'out_of_physical_fov_fraction': float(np.mean(~visible)),
        'car_box_out_of_physical_fov_fraction': float(np.mean(~np.all(corner_visible, axis=1))),
        'invalid_depth_fraction': float(np.mean(~valid)),
        'image_center_rms_normalized_valid_depth_only': rms(np.linalg.norm(uv[valid], axis=1)),
    }


def source_audit(manifest, check):
    results = {}
    hashes = manifest.get('source_sha256', {})
    check.require(bool(hashes), 'Manifest has no source hashes')
    for relative, expected in hashes.items():
        path = Path(relative)
        # Only read expected public project sources; never trust arbitrary paths
        # from a result manifest (absolute paths, parent traversal, secrets, etc.).
        allowed = (not path.is_absolute() and '..' not in path.parts and
                   ((path.parts[:2] == ('src', 'drone_following') and path.suffix == '.py') or
                    (path.parts[:1] == ('models',) and path.suffix == '.xml') or
                    relative in ('scripts/run_tracking_experiment.py', 'uv.lock')))
        check.require(allowed, f'Unexpected source-manifest path: {relative}')
        if not allowed:
            continue
        source = ROOT/path
        actual = hashlib.sha256(source.read_bytes()).hexdigest() if source.is_file() else None
        results[relative] = {'matches': actual == expected, 'expected': expected, 'actual': actual}
        check.require(actual == expected, f'Source hash mismatch: {relative}')
    return results


def audit_run(directory, result, cfg, check, expected_prediction_dim=None):
    name = name_for(result)
    with np.load(directory/f'{name}.npz', allow_pickle=False) as archive:
        arrays = {key: archive[key].copy() for key in archive.files}
    logs = json.loads((directory/f'{name}-diagnostics.json').read_text())
    requested = round(cfg['duration_s']/cfg['dt'])
    n = cfg['horizon']
    executed = len(arrays['inputs'])
    sample_count = executed+1
    prediction_dim = (7 if result['controller'] == 'team_baseline' else 9) if expected_prediction_dim is None else expected_prediction_dim
    if prediction_dim not in (7, 9, 13):
        raise ValueError('Expected prediction dimension must be 7, 9 or 13')
    check.require(result['requested_steps'] == requested, f'{name}: requested count mismatch')
    check.require(result['executed_steps'] == executed <= requested, f'{name}: executed count mismatch')
    check.require(result['completed'] == (executed == requested), f'{name}: false completion status')
    check.close(result['evaluated_duration_s'], executed*cfg['dt'], f'{name}: duration mismatch')
    expected_shapes = {
        'drone': (sample_count, 7), 'car': (sample_count, 7), 'inputs': (executed, 4),
        'quaternion_wxyz': (sample_count, 4), 'euler_rpy_rad': (sample_count, 3),
        'image_uv': (sample_count, 2), 'optical_depth': (sample_count,),
        'yaw_only_image_uv': (sample_count, 2), 'car_corner_uv': (sample_count, 8, 2),
        'car_corner_depth': (sample_count, 8), 'car_predictions': (executed, n+1, 7),
        'future_car_truth': (executed, n+1, 7),
        'drone_predictions': (executed, prediction_dim, n+1),
    }
    for key, shape in expected_shapes.items():
        check.require(key in arrays and arrays[key].shape == shape, f'{name}: unexpected {key} shape')
    if any(key not in arrays or arrays[key].shape != shape for key, shape in expected_shapes.items()):
        raise ValueError(f'{name}: cannot proceed with invalid shapes')
    for key in ('drone', 'car', 'inputs', 'quaternion_wxyz', 'euler_rpy_rad', 'optical_depth',
                'car_corner_depth', 'car_predictions', 'future_car_truth', 'drone_predictions'):
        check.require(np.all(np.isfinite(arrays[key])), f'{name}: nonfinite {key}')
    check.close(arrays['drone'][0], cfg['initial_state'], f'{name}: wrong initial state')
    check.close(np.linalg.norm(arrays['quaternion_wxyz'], axis=1), np.ones(sample_count), f'{name}: quaternion norm', atol=1e-10)
    check.require(np.all(np.isfinite(arrays['image_uv'][arrays['optical_depth'] > 1e-6])), f'{name}: nonfinite forward projection')
    check.require(np.all(np.isfinite(arrays['car_corner_uv'][arrays['car_corner_depth'] > 1e-6])), f'{name}: nonfinite forward corner projection')
    accepted = [row['solver'].get('accepted') is True for row in logs]
    expected_logs = executed if executed == requested else executed+1
    check.require(len(logs) == expected_logs, f'{name}: missing or extra solve log')
    check.require(accepted == [True]*executed+([False] if executed < requested else []), f'{name}: applied action after an unaccepted solve')
    check.require(result['accepted_solves'] == sum(accepted) == executed, f'{name}: accepted solve count')
    check.require(result['failed_solves'] == len(accepted)-sum(accepted), f'{name}: failed solve count')
    residuals = []
    for k, row in enumerate(logs):
        check.require(row['step'] == k, f'{name}: nonsequential step index at {k}')
        check.close(row['time_s'], k*cfg['dt'], f'{name}: timestamp off grid at {k}')
        solver, communication = row['solver'], row['communication']
        check.require(np.isfinite(solver['solve_ms']) and solver['solve_ms'] >= 0, f'{name}: invalid solve timing at {k}')
        age = communication['age_s']
        check.require(np.isfinite(age) and age >= -1e-9, f'{name}: invalid packet age at {k}')
        source_time = communication.get('source_timestamp_s', communication.get('source_timestamp'))
        if source_time is not None:
            check.close(source_time+age, k*cfg['dt'], f'{name}: source timestamp/age mismatch at {k}')
            check.require(source_time <= k*cfg['dt']+1e-9, f'{name}: current-state timestamp from future at {k}')
        if solver.get('accepted'):
            residual = solver.get('max_constraint_residual', np.nan)
            check.require(np.isfinite(residual) and 0 <= residual <= cfg['constraint_tolerance'], f'{name}: accepted residual exceeds tolerance at {k}')
            residuals.append(residual)
            if result['plant'] == 'mujoco_rigid_body':
                check.close(row['plant']['simulation_time_s'], (k+1)*cfg['dt'], f'{name}: plant time off grid at {k}', atol=1e-8)
                check.close(row['plant']['quaternion_wxyz'], arrays['quaternion_wxyz'][k+1], f'{name}: logged quaternion disagrees at {k}')
    tolerance = cfg['constraint_tolerance']
    check.require(np.all(np.abs(arrays['inputs'][:, :3]) <= 6.+tolerance), f'{name}: acceleration command bound')
    check.require(np.all(np.abs(arrays['inputs'][:, 3]) <= 2.+tolerance), f'{name}: yaw-rate command bound')
    if executed:
        prediction = arrays['drone_predictions']
        check.close(prediction[:, :7, 0], arrays['drone'][:-1], f'{name}: NLP initial state disagrees', atol=tolerance)
        check.require(np.all(prediction[:, 2, 1:] >= 2.-tolerance), f'{name}: accepted predicted altitude bound')
        if result['controller'] != 'team_baseline':
            limit = cfg['tracking_mpc']['max_speed_mps']
            check.require(np.all(np.sum(prediction[:, 3:6, 1:]**2, axis=1) <= limit**2+tolerance), f'{name}: accepted predicted speed constraint')
            tilt_limit = np.deg2rad(cfg['tracking_mpc']['max_tilt_deg'])
            check.require(np.all(np.abs(prediction[:, 7:9, 1:]) <= tilt_limit+tolerance), f'{name}: accepted predicted tilt bound')
        check.close(arrays['future_car_truth'][:, 0], arrays['car'][:-1], f'{name}: future truth horizon origin')
        if executed > 1:
            check.close(arrays['future_car_truth'][:-1, 1:], arrays['future_car_truth'][1:, :-1], f'{name}: overlapping future truth grid')
        if result['information_mode'] == 'perfect_lookahead':
            check.close(arrays['car_predictions'], arrays['future_car_truth'], f'{name}: oracle differs from future truth')
    uv, depth = project_arrays(arrays['drone'], arrays['car'][:, :3], arrays['quaternion_wxyz'], cfg['mpc']['cam_tilt_deg'])
    check.close(depth, arrays['optical_depth'], f'{name}: independent optical-depth transform', atol=1e-8)
    check.close(uv, arrays['image_uv'], f'{name}: independent actual-attitude image projection', atol=1e-8, equal_nan=True)
    metrics = recompute_metrics(arrays, cfg)
    for key, value in metrics.items():
        if value is None:
            check.require(result[key] is None, f'{name}: recomputed {key} mismatch')
        else:
            check.close(value, result[key], f'{name}: recomputed {key} mismatch', atol=1e-9)
    return {'name': name, 'completed': executed == requested, 'requested_steps': requested,
            'executed_steps': executed, 'duration_s': executed*cfg['dt'],
            'maximum_accepted_constraint_residual': max(residuals, default=None),
            'failure_return_status': logs[-1]['solver'].get('return_status') if executed < requested and logs else None,
            'recomputed_metrics': metrics}, arrays


def reintegrate(result, arrays, cfg, check):
    """Start a new plant and apply saved inputs, never assign saved future poses."""
    initial = cfg['initial_state']
    params = result['plant_parameters_and_final_diagnostics']
    plant = MuJoCoPlant(
        DroneState(initial[:3], initial[3:6], initial[6]), cfg['dt'],
        camera_tilt_deg=cfg['mpc']['cam_tilt_deg'], physics_dt=params['physics_dt_s'],
        mass=params['mass_kg'], inertia=params['inertia_kg_m2'],
        max_thrust=params['thrust_limits_N'][1], max_torque=params['torque_upper_body_Nm'],
        attitude_kp=params['attitude_kp_Nm'], attitude_kd=params['attitude_kd_Nm_s'])
    states, quaternion, uv, depths = [], [], [], []
    optional_feedback = {key: [] for key in ('angular_velocity_body_rad_s', 'yaw_reference_rad') if key in arrays}
    for k in range(len(arrays['drone'])):
        car = arrays['car'][k]
        plant.set_car(CarState(k*cfg['dt'], car[:3], car[3:6], car[6]))
        state = plant.state()
        states.append(np.r_[state.position, state.velocity, state.yaw])
        diagnostics = plant.diagnostics()
        quaternion.append(diagnostics['quaternion_wxyz'])
        for key, samples in optional_feedback.items():
            samples.append(diagnostics[key])
        image, depth = plant.camera_coordinates(car[:3])
        uv.append(image); depths.append(depth)
        if k < len(arrays['inputs']):
            control = arrays['inputs'][k]
            plant.step(control[:3], control[3])
    states, quaternion, uv, depths = map(np.asarray, (states, quaternion, uv, depths))
    errors = {}
    comparisons = [('state', states, arrays['drone']),
                   ('quaternion', quaternion, arrays['quaternion_wxyz']),
                   ('actual_camera_uv', uv, arrays['image_uv']),
                   ('actual_camera_depth', depths, arrays['optical_depth'])]
    comparisons.extend((key, np.asarray(values), arrays[key]) for key, values in optional_feedback.items())
    for label, value, expected in comparisons:
        check.close(value, expected, f'{SELECTED}: action reintegration {label} mismatch', atol=1e-8, equal_nan=True)
        finite = np.isfinite(value) & np.isfinite(expected)
        errors[label] = float(np.max(np.abs(value[finite]-expected[finite]))) if np.any(finite) else None
    return {'method': 'Fresh MuJoCo plant initialized once, stored acceleration/yaw-rate inputs integrated through mj_step; no future drone pose assignments',
            'executed_steps': len(arrays['inputs']), 'absolute_tolerance': 1e-8,
            'maximum_absolute_errors': errors,
            'scope': 'Determinism/reproducibility of illustrative rigid-body numerical physics; not hardware validation and not a solver rerun'}


def audit_communication(directory, manifest, cfg, check):
    records = manifest.get('communication_evaluation', [])
    requested, n = round(cfg['duration_s']/cfg['dt']), cfg['horizon']
    check.require({r['information_mode'] for r in records} == set(cfg['information_modes']), 'Missing full-route communication evaluation')
    for record in records:
        mode = record['information_mode']
        with np.load(directory/f'communication--{mode}.npz', allow_pickle=False) as data:
            predictions, truth, age = data['predictions'], data['truth'], data['packet_age_s']
            check.require(predictions.shape == truth.shape == (requested, n+1, 7), f'{mode}: full-route communication shape')
            check.require(age.shape == (requested,) and np.all(np.isfinite(age)) and np.all(age >= -1e-9), f'{mode}: communication ages')
            check.require(np.all(np.isfinite(predictions)) and np.all(np.isfinite(truth)), f'{mode}: nonfinite communication arrays')
            error = np.linalg.norm(predictions[:, :, :3]-truth[:, :, :3], axis=2)
            check.close(rms(error), record['position_rmse_m_all_horizons'], f'{mode}: communication all-horizon RMSE')
            check.close(rms(error[:, -1]), record['terminal_position_rmse_m'], f'{mode}: communication terminal RMSE')
            check.require(record['evaluated_source_steps'] == requested, f'{mode}: communication coverage mismatch')
            check.close(record['duration_s'], requested*cfg['dt'], f'{mode}: communication duration')
            if mode == 'perfect_lookahead':
                check.close(predictions, truth, f'{mode}: full-route oracle mismatch')
    return {'runs': len(records), 'common_source_steps': requested,
            'coverage': 'Communication prediction metrics cover the same full route independently of controller completion'}


def audit(directory):
    check = Check()
    manifest = json.loads((directory/'summary.json').read_text())
    cfg, results = manifest['config'], manifest['results']
    datetime.fromisoformat(manifest['timestamp_utc'])
    check.require(np.isfinite(cfg['dt']) and cfg['dt'] > 0, 'Invalid sampling interval')
    check.close(round(cfg['duration_s']/cfg['dt'])*cfg['dt'], cfg['duration_s'], 'Duration not on sample grid')
    expected = {'--'.join(parts) for parts in itertools.product(cfg['controllers'], cfg['plants'], cfg['information_modes'])}
    actual_names = [name_for(result) for result in results]
    check.require(set(actual_names) == expected and len(actual_names) == len(expected), 'Run matrix incomplete or duplicated')
    hashes = source_audit(manifest, check)
    verified, cached = [], {}
    for result in results:
        name = name_for(result)
        try:
            verified_run, arrays = audit_run(directory, result, cfg, check)
            verified.append(verified_run)
            cached[name] = arrays
        except (OSError, ValueError, KeyError, IndexError) as error:
            check.require(False, f'{name}: {type(error).__name__}: {error}')
    coverage = []
    for plant, information in itertools.product(cfg['plants'], cfg['information_modes']):
        names = [f'{controller}--{plant}--{information}' for controller in cfg['controllers']]
        if not all(name in cached for name in names):
            continue
        steps = [len(cached[name]['inputs']) for name in names]
        common = min(steps)
        coverage.append({'plant': plant, 'information_mode': information,
                         'equal_full_route_coverage': len(set(steps)) == 1 and steps[0] == round(cfg['duration_s']/cfg['dt']),
                         'common_prefix_steps': common, 'common_prefix_duration_s': common*cfg['dt'],
                         'runs': [{'name': name, 'executed_steps': count,
                                   'common_prefix_metrics': recompute_metrics(cached[name], cfg, common+1)}
                                  for name, count in zip(names, steps)]})
    reintegration = None
    if SELECTED in cached:
        target = next(result for result in results if name_for(result) == SELECTED)
        reintegration = reintegrate(target, cached[SELECTED], cfg, check)
    else:
        check.require(False, f'Missing selected numerical reintegration run: {SELECTED}')
    try:
        communication = audit_communication(directory, manifest, cfg, check)
    except (OSError, ValueError, KeyError, IndexError) as error:
        communication = {'error': str(error)}
        check.require(False, f'Communication audit: {error}')
    # Ensure the hashes used to validate/reintegrate did not change during audit.
    final_hashes = source_audit(manifest, check)
    check.require(final_hashes == hashes, 'Source files changed during audit')
    return {'kind': 'independent saved-data audit and fresh action reintegration; illustrative simulation only',
            'timestamp_utc': datetime.now(timezone.utc).isoformat(), 'directory': str(directory),
            'passed_data_integrity': not check.errors, 'checks': check.count, 'errors': check.errors,
            'source_hashes': hashes, 'requested_run_count': len(expected), 'recorded_run_count': len(results),
            'full_runs': sum(row['completed'] for row in verified),
            'partial_runs': [row['name'] for row in verified if not row['completed']],
            'runs': verified, 'coverage_comparisons': coverage, 'action_reintegration': reintegration,
            'full_route_communication': communication,
            'limitations': [
                'Partial runs may have valid logs but are not full successes; their original metrics cover different durations.',
                'Common-prefix metrics enable equal-time comparison only on the observed prefix, not proof of later performance.',
                'Accepted residuals are checked against logged values and saved state/input boundaries; full future input/slack/NLP vectors were not saved, so the entire NLP certificate cannot be independently reconstructed.',
                'Prediction timestamps are not stored in NPZ; solver/communication time grids and overlapping future-truth grids are checked.',
                'Causal prediction cannot be proven from output arrays alone; source hashes tie evidence to the implementation.',
                'No optimizer, graphics renderer, real vehicle, wireless hardware or physical experiment is rerun.',
            ]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', type=Path, nargs='+')
    args = parser.parse_args()
    all_pass = True
    for directory in args.directories:
        report = audit(directory)
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
        output = directory/f'audit-{stamp}.json'
        output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
        print(f"{directory}: data integrity {'PASS' if report['passed_data_integrity'] else 'FAIL'}; "
              f"{report['full_runs']}/{report['requested_run_count']} full runs; {report['checks']} checks")
        for error in report['errors']:
            print(f'  ERROR: {error}')
        print(f'Saved: {output}')
        all_pass &= report['passed_data_integrity']
    return 0 if all_pass else 1


if __name__ == '__main__':
    raise SystemExit(main())
