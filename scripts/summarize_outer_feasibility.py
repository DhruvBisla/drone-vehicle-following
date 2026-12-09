"""Summarize matched hard/soft outer-region runs without hiding partial runs.

Comparative quality metrics use the common duration of each hard/soft pair.
Completion and full observed trajectories are reported separately. This is a
report builder; independent physical/prediction checks live in the audit tool.
"""
import argparse
from copy import deepcopy
import csv
import hashlib
import itertools
import json
import os
from pathlib import Path

import numpy as np

from drone_following.framing_metrics import evaluate_framing

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR', str(ROOT/'.cache/matplotlib'))
os.environ['MPLBACKEND'] = 'Agg'
POLICIES = ('hard', 'soft')
ROUTES = ('team_route', 'smooth_lane_change')
CONTROLLERS = ('framing_fixed', 'framing_region', 'framing_region_area')
LABELS = dict(zip(CONTROLLERS, ('Fixed reference', 'Region', 'Region + area')))
MODE_LABELS = {'current_state_cv': 'Current CV', 'delayed_state_cv': 'Delayed CV',
               'perfect_lookahead': 'Oracle'}
FACE_LABELS = ('positive_x', 'positive_y', 'positive_z', 'negative_x', 'negative_y', 'negative_z')
STEP_ARRAYS = {'inputs', 'car_predictions', 'future_car_truth', 'drone_predictions'}


def read_json(path):
    return json.loads(path.read_text())


def read_arrays(path):
    with np.load(path, allow_pickle=False) as data:
        return {key: data[key].copy() for key in data.files}


def close(actual, expected, label):
    if actual is None or expected is None:
        if actual != expected:
            raise ValueError(f'Metric mismatch: {label}: {actual} vs {expected}')
    elif not np.allclose(actual, expected, atol=1e-11, rtol=1e-10, equal_nan=True):
        raise ValueError(f'Metric mismatch: {label}: {actual} vs {expected}')


def box_loss(arrays, cfg):
    limits = np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'], cfg['mpc']['fov_v_deg']])/2)
    visible = (arrays['car_corner_depth'] > 1e-6) & np.all(np.abs(arrays['car_corner_uv']) <= limits, axis=2)
    return float(np.mean(~np.all(visible, axis=1)))


def normalized_config(config):
    normalized = deepcopy(config)
    normalized.pop('description', None)
    for key in ('outer_constraint_mode', 'outer_slack_weight'):
        normalized['framing_mpc'].pop(key, None)
    return normalized


def run_key(result):
    return tuple(result[key] for key in ('controller', 'plant', 'information_mode'))


def prefix_metrics(arrays, config, steps):
    prefix = {key: value[:steps if key in STEP_ARRAYS else steps+1].copy()
              for key, value in arrays.items()}
    metrics = evaluate_framing(prefix, config)
    return {'box_out_pct': 100*box_loss(prefix, config),
            'preferred_region_rms_m': metrics['framing_preferred_region_distance_rms_m'],
            'area_relative_error_rms': metrics['framing_area_relative_error_rms_valid_only'],
            'area_valid_pct': 100*metrics['framing_area_valid_fraction'],
            'center_standoff_rmse_m': metrics['framing_center_standoff_rmse_m']}


def observed_metrics(arrays, result, logs, cfg, policy):
    recomputed = evaluate_framing(arrays, cfg)
    for key, value in recomputed.items():
        if isinstance(value, (int, float)) or value is None:
            close(value, result[key], key)
    close(box_loss(arrays, cfg), result['car_box_out_of_physical_fov_fraction'], 'box FOV')
    x, car = arrays['drone'], arrays['car']
    ground_distance = np.linalg.norm(x[:, :3]-car[:, :3], axis=1)
    speed = np.linalg.norm(x[:, 3:6], axis=1)
    close(ground_distance.min(), result['minimum_distance_m'], 'minimum ground distance')
    close(x[:, 2].min(), result['minimum_altitude_m'], 'minimum altitude')
    close(speed.max(), result['max_realized_speed_mps'], 'maximum speed')
    lo = np.asarray(cfg['framing_mpc']['following_region']['outer_min'])
    hi = np.asarray(cfg['framing_mpc']['following_region']['outer_max'])
    relative = arrays['framing_relative_position']
    faces = np.maximum(np.column_stack([relative-hi, lo-relative]), 0.)
    accepted = [row['solver'] for row in logs if row['solver']['accepted']]
    if len(accepted) != len(arrays['inputs']):
        raise ValueError('Accepted solve count does not equal executed input count')
    predicted_faces = []
    for solver in accepted:
        if solver.get('outer_constraint_mode', 'hard') != policy:
            raise ValueError('Solver policy disagrees with archive directory')
        if policy == 'soft':
            values = np.asarray(solver['prediction_outer_slack_faces_m'], dtype=float)
            if values.shape != (6, cfg['horizon']) or not np.isfinite(values).all():
                raise ValueError('Soft outer prediction slack has invalid shape or values')
            if values.min() < -cfg['constraint_tolerance']:
                raise ValueError('Soft outer prediction slack is negative beyond tolerance')
            close(values.max(), solver['prediction_outer_slack_max_m'], 'predicted outer slack maximum')
            close(solver['outer_slack_weight'], cfg['framing_mpc']['outer_slack_weight'], 'outer slack weight')
            predicted_faces.append(values.max(axis=1))
    times = np.array([row['solver']['solve_ms'] for row in logs])
    close(float(np.percentile(times, 95)) if len(times) else None, result['solve_ms_p95'], 'solve p95')
    metrics = {
        'outer_slack_weight': cfg['framing_mpc']['outer_slack_weight'] if policy == 'soft' else None,
        'observed_box_out_pct': 100*box_loss(arrays, cfg),
        'observed_preferred_region_rms_m': recomputed['framing_preferred_region_distance_rms_m'],
        'observed_area_relative_error_rms': recomputed['framing_area_relative_error_rms_valid_only'],
        'observed_area_valid_pct': 100*recomputed['framing_area_valid_fraction'],
        'observed_center_standoff_rmse_m': recomputed['framing_center_standoff_rmse_m'],
        'observed_outer_out_pct': 100*recomputed['framing_outer_region_outside_fraction'],
        'observed_outer_max_euclidean_violation_m': recomputed['framing_outer_region_max_violation_m'],
        'observed_min_ground_distance_m': float(ground_distance.min()),
        'observed_min_center_distance_m': recomputed['framing_min_center_distance_m'],
        'observed_ground_distance_violation_pct': 100*float(np.mean(ground_distance < cfg['mpc']['d_min']-1e-5)),
        'observed_min_altitude_m': float(x[:, 2].min()),
        'observed_max_speed_mps': float(speed.max()),
        'observed_min_center_depth_m': float(arrays['framing_center_depth'].min()),
        'solve_p95_ms': result['solve_ms_p95'],
        'solve_deadline_exceedance_pct': 100*result['solve_deadline_exceedance_fraction'],
        'predicted_outer_max_face_slack_m': float(np.max(predicted_faces)) if predicted_faces else None,
    }
    for i, face in enumerate(FACE_LABELS):
        metrics[f'observed_outer_{face}_max_violation_m'] = float(faces[:, i].max())
        metrics[f'predicted_outer_{face}_max_slack_m'] = float(np.max(predicted_faces, axis=0)[i]) if predicted_faces else None
    return metrics


def load_study(directory):
    runs, reports, loaded, evidence = [], {}, {}, []
    for route, policy in itertools.product(ROUTES, POLICIES):
        folder = directory/policy/route
        summary_path = folder/'summary.json'
        report = read_json(summary_path)
        cfg = report['config']
        if cfg.get('scenario') != route or cfg['framing_mpc'].get('outer_constraint_mode', 'hard') != policy:
            raise ValueError(f'Configuration does not match directory: {folder}')
        expected = set(itertools.product(cfg['controllers'], cfg['plants'], cfg['information_modes']))
        actual = [run_key(result) for result in report['results']]
        if not expected or set(actual) != expected or len(actual) != len(expected):
            raise ValueError(f'Incomplete or duplicate matrix: {folder}: {len(actual)}/{len(expected)}')
        if set(cfg['controllers']) != set(CONTROLLERS) or set(cfg['information_modes']) != set(MODE_LABELS) or cfg['plants'] != ['mujoco_rigid_body']:
            raise ValueError('This study requires three framing controllers, three information modes, and the MuJoCo plant')
        reports[policy, route] = report
        evidence.append({'path': str(summary_path.relative_to(directory)),
                         'sha256': hashlib.sha256(summary_path.read_bytes()).hexdigest()})
        for result in report['results']:
            key = run_key(result)
            name = '--'.join(key)
            arrays = read_arrays(folder/f'{name}.npz')
            logs = read_json(folder/f'{name}-diagnostics.json')
            steps = len(arrays['inputs'])
            if steps != result['executed_steps'] or len(arrays['drone']) != steps+1 or len(arrays['car']) != steps+1:
                raise ValueError(f'Execution/state count mismatch: {folder}/{name}')
            requested = round(cfg['duration_s']/cfg['dt'])
            if result['requested_steps'] != requested or result['completed'] != (steps == requested):
                raise ValueError(f'Completion mismatch: {folder}/{name}')
            row = dict(policy=policy, route=route, controller=key[0], plant=key[1], information_mode=key[2],
                       completed=result['completed'], executed_steps=steps, requested_steps=requested,
                       observed_duration_s=steps*cfg['dt'],
                       **observed_metrics(arrays, result, logs, cfg, policy))
            runs.append(row)
            loaded[policy, route, *key] = arrays
    pairs = []
    for route in ROUTES:
        hard, soft = reports['hard', route], reports['soft', route]
        if normalized_config(hard['config']) != normalized_config(soft['config']):
            raise ValueError(f'Unmatched configurations: {route}')
        # Replay/visual assets may change in a parallel display task. Numerical
        # source files, the runner and the active physical model must match.
        numerical = lambda record: {k: v for k, v in record['source_sha256'].items()
                                    if k.startswith('src/') or k in ('scripts/run_tracking_experiment.py',
                                                                    'models/tracking_quadrotor.xml', 'uv.lock')}
        if numerical(hard) != numerical(soft):
            raise ValueError(f'Numerical sources differ across policies: {route}')
        cfg = hard['config']
        for mode in cfg['information_modes']:
            predictions = [read_arrays(directory/policy/route/f'communication--{mode}.npz') for policy in POLICIES]
            if predictions[0].keys() != predictions[1].keys() or any(
                not np.array_equal(predictions[0][key], predictions[1][key], equal_nan=True) for key in predictions[0]
            ):
                raise ValueError(f'Communication histories differ: {route}/{mode}')
        for result in hard['results']:
            key = run_key(result)
            arrays = {p: loaded[p, route, *key] for p in POLICIES}
            steps = min(len(a['inputs']) for a in arrays.values())
            if not np.array_equal(arrays['hard']['car'][:steps+1], arrays['soft']['car'][:steps+1]):
                raise ValueError(f'Ground-truth route differs: {route}/{key}')
            pair = dict(route=route, controller=key[0], plant=key[1], information_mode=key[2],
                        common_prefix_steps=steps, common_prefix_duration_s=steps*cfg['dt'])
            for policy in POLICIES:
                row = next(r for r in runs if (r['policy'], r['route'], r['controller'], r['plant'], r['information_mode']) == (policy, route, *key))
                pair.update({f'{policy}_{field}': row[field] for field in ('completed', 'executed_steps', 'requested_steps')})
                pair.update({f'{policy}_prefix_{field}': value for field, value in prefix_metrics(arrays[policy], cfg, steps).items()})
            pairs.append(pair)
    return runs, pairs, reports, loaded, evidence


def write_csv(path, rows):
    with path.open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def format_number(value, places=3):
    return 'n/a' if value is None else f'{value:.{places}f}'


def write_readme(directory, runs, pairs, counts):
    penalties = ', '.join(f'{w:g}' for w in sorted({r['outer_slack_weight'] for r in runs if r['policy'] == 'soft'}))
    lines = ['# Hard versus soft outer-region feasibility', '',
             f"Completed requested runs: hard {counts['hard']['completed']}/{counts['hard']['runs']}; "
             f"soft {counts['soft']['completed']}/{counts['soft']['runs']}.", '',
             'The only configured change within each pair is the outer-region policy. The soft candidate adds six nonnegative face slacks in meters, '
             f'with a 1 m normalization and per-stage penalty `weight * (sum(slack) + sum(slack^2))`, where weight = {penalties}. Bounds, camera, target geometry, MPC horizon, '
             'physical limits, preferred-region/area objectives, initial condition and communication realization match. The original hard formulation remains available.', '',
             'Pairwise FOV, preferred-region and area comparisons below use the same prefix duration, including initialization. Completion is reported separately. '
             'A partial hard trajectory is never counted as a full-duration success. The oracle is perfect lookahead, not a communication implementation.', '',
             '| Route | Objective | Information | Hard steps | Soft steps | Common duration [s] | Box outside H / S [%] | Region RMS H / S [m] | Area error RMS H / S |',
             '|---|---|---|---:|---:|---:|---:|---:|---:|']
    for p in pairs:
        pair = lambda name, places: f"{format_number(p['hard_prefix_'+name], places)} / {format_number(p['soft_prefix_'+name], places)}"
        lines.append(f"| {p['route']} | {LABELS[p['controller']]} | {MODE_LABELS[p['information_mode']]} | "
                     f"{p['hard_executed_steps']}/{p['hard_requested_steps']} | {p['soft_executed_steps']}/{p['soft_requested_steps']} | "
                     f"{p['common_prefix_duration_s']:g} | {pair('box_out_pct', 1)} | {pair('preferred_region_rms_m', 3)} | {pair('area_relative_error_rms', 3)} |")
    lines += ['', '## Soft trajectories over their full observed duration', '',
              'These are observed-trajectory metrics, not hard/soft quality differences. A stopped soft run, if any, is explicitly marked by its step count. '
              'Outer distance is Euclidean distance to the original box; per-face maxima and predicted face slacks are separate fields in `runs.csv` and `comparison.json`. '
              'Outside fractions use a `1e-5 m` threshold. The center-depth minimum uses actual attitude; separation still uses the ground-reference point.', '',
              '| Route | Objective | Information | Steps | Box outside [%] | Outer outside [%] | Max outer distance [m] | Min ground distance [m] | Min center distance [m] | Min altitude [m] | Max speed [m/s] | Min center depth [m] | Solve p95 [ms] |',
              '|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for r in runs:
        if r['policy'] != 'soft':
            continue
        lines.append(f"| {r['route']} | {LABELS[r['controller']]} | {MODE_LABELS[r['information_mode']]} | {r['executed_steps']}/{r['requested_steps']} | "
                     f"{r['observed_box_out_pct']:.1f} | {r['observed_outer_out_pct']:.1f} | {r['observed_outer_max_euclidean_violation_m']:.3f} | "
                     f"{r['observed_min_ground_distance_m']:.3f} | {r['observed_min_center_distance_m']:.3f} | {r['observed_min_altitude_m']:.3f} | "
                     f"{r['observed_max_speed_mps']:.3f} | {r['observed_min_center_depth_m']:.3f} | {format_number(r['solve_p95_ms'], 1)} |")
    lines += ['', 'The outer box is an operating preference in the soft candidate, not an invariant or certified safe set. '
              'Physical prediction limits remain hard, while FOV/depth-to-corners and ground-point separation retain the previously defined soft penalties. '
              'Successful optimization and completion do not establish recursive feasibility or physical safety.', '',
              'Timing is descriptive on a shared desktop. Simulation waits for optimization; these runs do not model compute-delay effects or establish real-time performance.', '',
              'Files: `comparison.csv` contains the common-prefix pairs; `runs.csv` contains all full observed-run metrics; '
              '`comparison.json` combines both and records checked summary hashes. `failure-trajectories.png/.pdf` shows the originally failed conditions. '
              'Run `python scripts/summarize_outer_feasibility.py <directory>` from the project environment to regenerate this report.', '']
    (directory/'README.md').write_text('\n'.join(lines))


def plot_failures(directory, baseline_path, reports, loaded):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    baseline = read_json(baseline_path)
    route = baseline['config']['scenario']
    failures = [r for r in baseline['results'] if not r['completed']]
    keys = [run_key(r) for r in failures]
    if len(set(keys)) != len(keys):
        raise ValueError('Duplicate original failures')
    if not failures:
        return {'original_failure_count': 0, 'figure': None, 'reason': 'No failed conditions in reference archive'}
    cfg = reports['hard', route]['config']
    if normalized_config(cfg) != normalized_config(baseline['config']):
        raise ValueError('Original failed-run configuration differs from current matched hard study')
    for key in keys:
        if any((policy, route, *key) not in loaded for policy in POLICIES):
            raise ValueError(f'Original failure missing from new matrix: {key}')
    fig, axes = plt.subplots(len(failures), 2, figsize=(11.2, 2.45*len(failures)+1), squeeze=False, layout='constrained')
    lo = cfg['framing_mpc']['following_region']['outer_min']
    hi = cfg['framing_mpc']['following_region']['outer_max']
    colors = {'hard': '#566f86', 'soft': '#bd7b36'}
    records = []
    for row, result in enumerate(failures):
        key = run_key(result)
        hard_steps = len(loaded['hard', route, *key]['inputs'])
        hard_stopped = hard_steps < round(cfg['duration_s']/cfg['dt'])
        records.append({'controller': key[0], 'plant': key[1], 'information_mode': key[2],
                        'original_stop_time_s': result['executed_steps']*cfg['dt'],
                        'rerun_hard_stop_time_s': hard_steps*cfg['dt'] if hard_stopped else None})
        for col, dimension in enumerate((0, 2)):
            ax = axes[row, col]
            for policy in POLICIES:
                a = loaded[policy, route, *key]
                times = np.arange(len(a['drone']))*cfg['dt']
                values = a['framing_relative_position'][:, dimension]
                ax.plot(times, values, color=colors[policy], lw=1.8, alpha=.95,
                        ls='-' if policy == 'soft' else '--', label=policy.title())
                if len(a['inputs']) < round(cfg['duration_s']/cfg['dt']):
                    ax.plot(times[-1], values[-1], 'x', color=colors[policy], ms=7, mew=1.6)
            lower, upper = lo[dimension], hi[dimension]
            # Both box bounds appear even when only one is active; shading
            # identifies the direction of each inadmissible half-space.
            ax.axhline(lower, color='#9a4e45', lw=.9)
            ax.axhline(upper, color='#9a4e45', lw=.9)
            ylo, yhi = ax.get_ylim()
            span = max(yhi-ylo, 1.)
            ax.set_ylim(ylo-.025*span, yhi+.025*span)
            ylo, yhi = ax.get_ylim()
            ax.axhspan(ylo, lower, color='#9a4e45', alpha=.06)
            ax.axhspan(upper, yhi, color='#9a4e45', alpha=.06)
            if hard_stopped:
                ax.axvline(hard_steps*cfg['dt'], color='#566f86', lw=1., ls=':')
                ax.text(hard_steps*cfg['dt']+.16, yhi-.07*(yhi-ylo), f'{hard_steps*cfg["dt"]:g} s',
                        fontsize=8, color='#566f86', va='top')
            ax.set_xlim(0, cfg['duration_s'])
            ax.set_ylabel(('Longitudinal offset $r_x$ [m]' if dimension == 0 else 'Height above car center $r_z$ [m]'), fontsize=9)
            ax.set_title(f"{LABELS[key[0]]} / {MODE_LABELS[key[2]]}", fontsize=10, loc='left')
            ax.grid(alpha=.18)
            if row == len(failures)-1:
                ax.set_xlabel('Simulation time [s]')
    handles = [Line2D([], [], color=colors['hard'], ls='--', label='Hard outer'),
               Line2D([], [], color=colors['soft'], label='Soft outer'),
               Line2D([], [], color='#9a4e45', label='Original outer bounds'),
               Line2D([], [], color=colors['hard'], ls=':', label='Hard stop time'),
               Line2D([], [], color='#333333', ls='none', marker='x', label='Run stopped')]
    fig.legend(handles=handles, loc='outside lower center', ncol=5, frameon=False, fontsize=9)
    fig.suptitle('Outer-region feasibility: originally failed conditions\nRealized car-frame positions; each trajectory ends at its last accepted command', fontsize=12)
    fig.savefig(directory/'failure-trajectories.png', dpi=180)
    fig.savefig(directory/'failure-trajectories.pdf')
    plt.close(fig)
    return {'original_failure_count': len(failures), 'figure': 'failure-trajectories.png', 'cases': records}


def summarize(directory, baseline_path):
    runs, pairs, reports, loaded, evidence = load_study(directory)
    counts = {policy: {'runs': sum(r['policy'] == policy for r in runs),
                       'completed': sum(r['policy'] == policy and r['completed'] for r in runs)} for policy in POLICIES}
    figures = plot_failures(directory, baseline_path, reports, loaded)
    record = {'scope': 'Matched hard/soft outer-region policy comparison; quality comparisons use pairwise common prefixes.',
              'counts': counts, 'checks': {'complete_matrices': True, 'matched_configs': True,
                                          'identical_numerical_sources_within_pairs': True,
                                          'identical_communication_histories': True,
                                          'reported_metrics_recomputed': True},
              'summary_files': evidence, 'summary_script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              'failure_baseline': {'path': str(baseline_path), 'sha256': hashlib.sha256(baseline_path.read_bytes()).hexdigest()},
              'trajectory_figure': figures, 'pairs': pairs, 'runs': runs}
    (directory/'comparison.json').write_text(json.dumps(record, indent=2, allow_nan=False)+'\n')
    write_csv(directory/'comparison.csv', pairs)
    write_csv(directory/'runs.csv', runs)
    write_readme(directory, runs, pairs, counts)
    print(json.dumps({'directory': str(directory), 'counts': counts, 'pairs': len(pairs), 'figure_cases': figures['original_failure_count']}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--failure-baseline', type=Path, default=ROOT/'results/framing-20261208/team_route/summary.json')
    args = parser.parse_args()
    summarize(args.directory, args.failure_baseline)
