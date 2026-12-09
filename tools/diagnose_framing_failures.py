"""Local diagnostic solves only; never integrates an unaccepted command."""
from copy import deepcopy
from datetime import datetime, timezone
import json
from pathlib import Path
import argparse
import hashlib
import time

import numpy as np

from drone_following.controller import SolveFailure
from drone_following.framing import relative_position
from drone_following.state import CarState, DroneState
from drone_following.tracking_mpc import TrackingMPCController, optical_coordinates
import casadi as ca

ROOT = Path(__file__).resolve().parents[1]
OUT = None


def constraints(controller):
    try:
        o = controller.opti
        values = np.asarray(o.debug.value(o.g)).ravel()
        lo = np.asarray(o.debug.value(o.lbg)).ravel()
        hi = np.asarray(o.debug.value(o.ubg)).ravel()
        residuals = np.maximum(np.maximum(lo-values, values-hi), 0.)
        indices = np.argsort(residuals)[-8:][::-1]
        return {'maximum_residual': float(residuals.max()), 'finite': bool(np.all(np.isfinite(values))),
                'largest_residuals': [{'index': int(i), 'residual': float(residuals[i]), 'value': float(values[i]),
                                       'lower': float(lo[i]) if np.isfinite(lo[i]) else None,
                                       'upper': float(hi[i]) if np.isfinite(hi[i]) else None,
                                       'description': o.debug.g_describe(int(i))}
                                      for i in indices if residuals[i] > 1e-10],
                'warning': 'Rejected diagnostic iterate only; no command is executed and this is not a feasibility certificate.'}
    except Exception as exc:
        return {'unavailable': str(exc)}


def run_case(directory, result, cfg, soft_outer_weight=None, soft_braking_weight=None):
    name = '--'.join(result[key] for key in ('controller', 'plant', 'information_mode'))
    logs = json.loads((directory/f'{name}-diagnostics.json').read_text())
    arrays = dict(np.load(directory/f'{name}.npz', allow_pickle=False))
    failed_step = len(arrays['inputs'])
    assert not logs[-1]['solver']['accepted']
    full = np.load(directory/f"communication--{result['information_mode']}.npz", allow_pickle=False)
    forecast = full['predictions'][failed_step]
    prediction = tuple(CarState((failed_step+j)*cfg['dt'], p[:3], p[3:6], p[6])
                       for j, p in enumerate(forecast))
    x = arrays['drone'][-1]
    attitude = arrays['euler_rpy_rad'][-1]
    settings = deepcopy(cfg['tracking_mpc'])
    settings.update(cfg['framing_mpc'])
    settings['visibility_target'] = 'box'
    settings['following_objective'] = 'fixed' if result['controller'] == 'framing_fixed' else 'region'
    settings['weights']['image_area'] = 1. if result['controller'] == 'framing_region_area' else 0.
    initial = DroneState(x[:3], x[3:6], x[6])
    state9 = np.r_[x, attitude[:2]]
    current_relative = np.asarray(relative_position(ca.DM(x[:3]), ca.DM(forecast[0, :3]), forecast[0, 6], .75)).ravel()
    truth_relative = np.asarray(relative_position(ca.DM(x[:3]), ca.DM(arrays['car'][-1, :3]), arrays['car'][-1, 6], .75)).ravel()
    current_depth = float(optical_coordinates(ca.DM(state9), ca.DM(forecast[0, :3]+[0., 0., .75]), np.deg2rad(25.))[2])
    lo = np.array(settings['following_region']['outer_min']); hi = np.array(settings['following_region']['outer_max'])
    report = {
        'name': name, 'route': directory.name, 'failed_step': failed_step, 'failed_time_s': failed_step*cfg['dt'],
        'original_failure': logs[-1], 'last_realized_state': x.tolist(), 'last_realized_attitude_rpy': attitude.tolist(),
        'last_accepted_action': arrays['inputs'][-1].tolist(),
        'received_current_car': forecast[0].tolist(), 'true_current_car': arrays['car'][-1].tolist(),
        'current_relative_to_received_center': current_relative.tolist(),
        'current_relative_to_true_center': truth_relative.tolist(),
        'outer_margin_to_received_prediction_m': np.minimum(current_relative-lo, hi-current_relative).tolist(),
        'current_received_center_optical_depth_m': current_depth,
        'initialization_scope': 'New controller at the failed state; actual previous accepted first input retained. Original full warm-start U and region slack were not archived, so this is not an exact warm-start reproduction.',
        'attempts': [],
    }
    attempts = ([('soft_braking_250', 250, False)] if soft_braking_weight is not None else
                [('soft_outer_250', 250, False)] if soft_outer_weight is not None else
                [('cold_250', 250, False), ('cold_2000', 2000, False), ('expanded_outer_2000', 2000, True)])
    for label, iterations, relaxed in attempts:
        local = deepcopy(settings)
        if soft_outer_weight is not None:
            local.update(outer_constraint_mode='soft', outer_slack_weight=soft_outer_weight)
        if soft_braking_weight is not None:
            local.update(braking_constraint_mode='soft', braking_slack_weight=soft_braking_weight)
        if relaxed:
            local['following_region']['outer_min'] = [-1000., -1000., -1000.]
            local['following_region']['outer_max'] = [1000., 1000., 1000.]
        controller = TrackingMPCController(cfg['horizon'], cfg['dt'], cfg['constraint_tolerance'], **local)
        controller.last_action = arrays['inputs'][-1].copy()
        controller.opti.solver('ipopt', {'print_time': False}, {'print_level': 0, 'max_iter': iterations})
        started = time.perf_counter()
        attempt = {'label': label, 'max_iter': iterations, 'expanded_outer_region': relaxed,
                   'soft_outer_weight': soft_outer_weight, 'soft_braking_weight': soft_braking_weight}
        try:
            solution = controller.solve(initial, prediction, attitude_rpy=attitude)
            attempt.update(accepted=True, diagnostics=solution.diagnostics, first_action=solution.action.tolist())
            relatives = np.array([np.asarray(relative_position(ca.DM(solution.states[:3, j]),
                                                              ca.DM(forecast[j, :3]), forecast[j, 6], .75)).ravel()
                                  for j in range(1, cfg['horizon']+1)])
            depths = np.array([float(optical_coordinates(ca.DM(solution.states[:, j]),
                                                         ca.DM(forecast[j, :3]+[0., 0., .75]), np.deg2rad(25.))[2])
                               for j in range(1, cfg['horizon']+1)])
            attempt['minimum_predicted_margin_to_original_outer_box_m'] = float(np.minimum(relatives-lo, hi-relatives).min())
            attempt['minimum_predicted_center_depth_m'] = float(depths.min())
            attempt['predicted_relative_positions'] = relatives.tolist()
        except SolveFailure as exc:
            attempt.update(accepted=False, diagnostics=exc.diagnostics, rejected_iterate=constraints(controller))
        attempt['wall_seconds'] = time.perf_counter()-started
        stats = controller.opti.stats()
        attempt['iteration_count'] = stats.get('iter_count')
        report['attempts'].append(attempt)
        (OUT/f'{directory.name}--{name}.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
        print(json.dumps({'name': name, 'attempt': label, 'accepted': attempt['accepted'],
                          'status': attempt['diagnostics'].get('return_status'),
                          'iteration_count': attempt['iteration_count'], 'wall_seconds': attempt['wall_seconds']}), flush=True)
        # An accepted same-constraint solve already disproves infeasibility of
        # this frozen NLP; further relaxation cannot clarify that question.
        if attempt['accepted'] and not relaxed and soft_outer_weight is None and soft_braking_weight is None:
            break
    return report


def main():
    global OUT
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path, help='Archived route directory containing summary.json')
    parser.add_argument('--output', type=Path, required=True, help='New directory for diagnostic solves')
    parser.add_argument('--soft-outer-weight', type=float, help='Test only the soft outer candidate at the original failed states')
    parser.add_argument('--soft-braking-weight', type=float, help='Test a penalized reserve at stopped hard-braking states')
    args = parser.parse_args()
    OUT = args.output
    if OUT.exists() and any(OUT.iterdir()):
        parser.error('Use a fresh output directory to preserve diagnosis evidence')
    OUT.mkdir(parents=True, exist_ok=True)
    manifest = json.loads((args.directory/'summary.json').read_text())
    failures = [r for r in manifest['results'] if not r['completed']]
    if manifest['config']['framing_mpc']['target_height_m'] != .75 or manifest['config']['mpc']['cam_tilt_deg'] != 25.:
        parser.error('This diagnostic is scoped to the recorded 0.75 m center and 25 degree camera study')
    if args.soft_outer_weight is not None and (not np.isfinite(args.soft_outer_weight) or args.soft_outer_weight <= 0):
        parser.error('Soft outer weight must be finite and positive')
    if args.soft_braking_weight is not None and (not np.isfinite(args.soft_braking_weight) or args.soft_braking_weight <= 0):
        parser.error('Soft braking weight must be finite and positive')
    reports = [run_case(args.directory, result, manifest['config'], args.soft_outer_weight, args.soft_braking_weight) for result in failures]
    summary = {'kind': 'Frozen failed-state diagnostic optimization only; no command execution',
               'timestamp_utc': datetime.now(timezone.utc).isoformat(),
               'diagnostic_script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
               'numerical_source_sha256_at_diagnosis': {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                                                       for p in sorted((ROOT/'src/drone_following').glob('*.py'))},
               'numerical_source_sha256_at_original_run': manifest['source_sha256'],
               'cases': reports}
    (OUT/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    print(f'Saved {len(reports)} diagnostic cases in {OUT}', flush=True)


if __name__ == '__main__':
    main()
