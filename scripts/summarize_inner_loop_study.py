"""Compare inner-loop-aware and prior lag MPC on matched car-following cases.

Quality comparisons use pairwise common prefixes. Full observed metrics and
one-step model errors retain each run's own coverage and trajectory. Reports
are written only after both complete experiment matrices have been archived.
"""
import argparse
from copy import deepcopy
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np

from summarize_outer_feasibility import (CONTROLLERS, LABELS, MODE_LABELS, ROOT, ROUTES,
                                         close, format_number, observed_metrics,
                                         prefix_metrics, read_arrays, read_json,
                                         run_key, write_csv)

VARIANTS = ('lag', 'inner_loop')
VARIANT_LABELS = {'lag': 'Prior attitude-lag MPC', 'inner_loop': 'Inner-loop-aware MPC'}
STRICT_SOURCES = ('src/drone_following/mujoco_plant.py', 'models/tracking_quadrotor.xml',
                  'src/drone_following/communication.py', 'src/drone_following/scenarios.py',
                  'src/drone_following/state.py', 'src/drone_following/target_geometry.py', 'uv.lock')


def matched_config(config):
    config = deepcopy(config)
    config.pop('description', None)
    config['tracking_mpc'].pop('prediction_model', None)
    config['tracking_mpc'].pop('inner_loop_substeps', None)
    for key in ('controllers', 'plants', 'information_modes'):
        config[key] = sorted(config[key])
    return config


def one_step_errors(arrays, steps=None):
    """Compare saved stage-1 predictions to the next realized sample only."""
    steps = len(arrays['inputs']) if steps is None else steps
    if not 0 <= steps <= len(arrays['inputs']):
        raise ValueError('Invalid one-step evaluation coverage')
    fields = ('position_vector_rmse_m', 'position_vector_max_m', 'velocity_vector_rmse_mps',
              'velocity_vector_max_mps', 'vertical_velocity_rmse_mps', 'vertical_velocity_max_abs_mps',
              'yaw_wrapped_rmse_deg', 'yaw_wrapped_max_abs_deg', 'attitude_geodesic_rmse_deg',
              'attitude_geodesic_max_deg', 'body_omega_vector_rmse_rad_s')
    if steps == 0:
        return dict(samples=0, **dict.fromkeys(fields, None))
    predicted = arrays['drone_predictions'][:steps, :, 1]
    truth = arrays['drone'][1:steps+1]
    delta = predicted[:, :7]-truth
    yaw_error = np.arctan2(np.sin(delta[:, 6]), np.cos(delta[:, 6]))
    yaw, roll, pitch = predicted[:, 6], predicted[:, 7], predicted[:, 8]
    cy, sy, cr, sr, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    rotations = np.stack([cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr,
                          sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr,
                          -sp, cp*sr, cp*cr], axis=-1).reshape(-1, 3, 3)
    w, x, y, z = arrays['quaternion_wxyz'][1:steps+1].T
    realized_rotations = np.stack([1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w),
                                  2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w),
                                  2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)], axis=-1).reshape(-1, 3, 3)
    relative = rotations.transpose(0, 2, 1) @ realized_rotations
    angle = np.rad2deg(np.arccos(np.clip((np.trace(relative, axis1=1, axis2=2)-1)/2, -1., 1.)))
    rms = lambda values: float(np.sqrt(np.mean(np.asarray(values)**2)))
    result = dict(samples=steps,
                  position_vector_rmse_m=rms(np.linalg.norm(delta[:, :3], axis=1)),
                  position_vector_max_m=float(np.linalg.norm(delta[:, :3], axis=1).max()),
                  velocity_vector_rmse_mps=rms(np.linalg.norm(delta[:, 3:6], axis=1)),
                  velocity_vector_max_mps=float(np.linalg.norm(delta[:, 3:6], axis=1).max()),
                  vertical_velocity_rmse_mps=rms(delta[:, 5]), vertical_velocity_max_abs_mps=float(np.abs(delta[:, 5]).max()),
                  yaw_wrapped_rmse_deg=rms(np.rad2deg(yaw_error)), yaw_wrapped_max_abs_deg=float(np.abs(np.rad2deg(yaw_error)).max()),
                  attitude_geodesic_rmse_deg=rms(angle), attitude_geodesic_max_deg=float(angle.max()),
                  body_omega_vector_rmse_rad_s=None)
    if predicted.shape[1] == 13:
        omega_error = predicted[:, 9:12]-arrays['angular_velocity_body_rad_s'][1:steps+1]
        result['body_omega_vector_rmse_rad_s'] = rms(np.linalg.norm(omega_error, axis=1))
    return result


def validate_arrays(arrays, logs, cfg, variant, result):
    n, steps, dimension = cfg['horizon'], len(arrays['inputs']), 13 if variant == 'inner_loop' else 9
    if arrays['drone_predictions'].shape != (steps, dimension, n+1):
        raise ValueError('Prediction dimension/coverage disagrees with model')
    if arrays['drone'].shape != (steps+1, 7) or len(arrays['quaternion_wxyz']) != steps+1:
        raise ValueError('Realized-state coverage is inconsistent')
    accepted = [row for row in logs if row['solver']['accepted']]
    if len(accepted) != steps or result['executed_steps'] != steps:
        raise ValueError('Accepted/executed step count mismatch')
    requested = round(cfg['duration_s']/cfg['dt'])
    if result['requested_steps'] != requested or result['completed'] != (steps == requested):
        raise ValueError('Completion mismatch')
    if not np.isfinite(arrays['drone_predictions']).all():
        raise ValueError('Non-finite prediction states')
    if steps:
        initial = np.column_stack([arrays['drone'][:-1], arrays['euler_rpy_rad'][:-1, :2]])
        if not np.allclose(arrays['drone_predictions'][:, :9, 0], initial, atol=cfg['constraint_tolerance'], rtol=0):
            raise ValueError('Prediction start does not match current feedback')
    if variant == 'inner_loop':
        for key, shape in [('angular_velocity_body_rad_s', (steps+1, 3)), ('yaw_reference_rad', (steps+1,)),
                           ('control_predictions', (steps, 4, n))]:
            if key not in arrays or arrays[key].shape != shape or not np.isfinite(arrays[key]).all():
                raise ValueError(f'Invalid new-model array: {key}')
        if steps:
            expected = np.column_stack([arrays['angular_velocity_body_rad_s'][:-1], arrays['yaw_reference_rad'][:-1]])
            if not np.allclose(arrays['drone_predictions'][:, 9:13, 0], expected, atol=cfg['constraint_tolerance'], rtol=0):
                raise ValueError('New prediction does not initialize from current omega/yaw reference')
            if not np.allclose(arrays['control_predictions'][:, :, 0], arrays['inputs'], atol=1e-12, rtol=0):
                raise ValueError('Applied commands differ from saved first predicted controls')


def load_study(directory, baseline_directory):
    reports, loaded, runs, evidence, source_differences = {}, {}, [], [], []
    roots = {'lag': baseline_directory, 'inner_loop': directory}
    for route, variant in itertools.product(ROUTES, VARIANTS):
        folder = roots[variant]/route
        path = folder/'summary.json'
        report = read_json(path)
        cfg = report['config']
        expected = set(itertools.product(CONTROLLERS, ('mujoco_rigid_body',), MODE_LABELS))
        actual = [run_key(result) for result in report['results']]
        if set(actual) != expected or len(actual) != len(expected):
            raise ValueError(f'Incomplete or duplicate matrix: {path}: {len(actual)}/{len(expected)}')
        configured = set(itertools.product(cfg['controllers'], cfg['plants'], cfg['information_modes']))
        if configured != expected or cfg.get('scenario') != route:
            raise ValueError('Unexpected condition set or route')
        if cfg['framing_mpc'].get('outer_constraint_mode') != 'soft' or cfg['framing_mpc'].get('vertical_braking_guard') is not None:
            raise ValueError('Expected soft outer region and no braking reserve in both models')
        model = cfg['tracking_mpc'].get('prediction_model', 'attitude_lag')
        if model != ('inner_loop' if variant == 'inner_loop' else 'attitude_lag'):
            raise ValueError('Prediction model disagrees with source directory')
        if variant == 'inner_loop' and cfg['tracking_mpc'].get('inner_loop_substeps') != 5:
            raise ValueError('The inner-loop model must retain the frozen five-substep default')
        reports[variant, route] = report
        evidence.append({'variant': variant, 'route': route, 'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
        for result in report['results']:
            key = run_key(result); name = '--'.join(key)
            arrays = read_arrays(folder/f'{name}.npz')
            logs = read_json(folder/f'{name}-diagnostics.json')
            validate_arrays(arrays, logs, cfg, variant, result)
            full = observed_metrics(arrays, result, logs, cfg, 'soft')
            prediction = one_step_errors(arrays)
            steps = len(arrays['inputs'])
            runs.append(dict(variant=variant, route=route, controller=key[0], plant=key[1], information_mode=key[2],
                             completed=result['completed'], executed_steps=steps, requested_steps=result['requested_steps'],
                             observed_duration_s=steps*cfg['dt'], observed_state_samples=steps+1,
                             one_step_error_scope='Own realized trajectory and executed commands; not the same state/command sequence across models.',
                             **full, **{f'one_step_{k}': v for k, v in prediction.items()}))
            loaded[variant, route, *key] = arrays
    pairs = []
    for route in ROUTES:
        old, new = reports['lag', route], reports['inner_loop', route]
        if matched_config(old['config']) != matched_config(new['config']):
            raise ValueError(f'Configuration differs beyond model/substeps and list ordering: {route}')
        for key in STRICT_SOURCES:
            if key not in old['source_sha256'] or old['source_sha256'][key] != new['source_sha256'].get(key):
                raise ValueError(f'Physical plant/communication/scenario source changed: {key}')
        source_keys = old['source_sha256'].keys() | new['source_sha256'].keys()
        changes = sorted(key for key in source_keys if old['source_sha256'].get(key) != new['source_sha256'].get(key))
        source_differences.append({'route': route, 'changed_or_added_files': changes,
                                  'scope': 'Strict physical/communication/scenario files match. Other source changes are recorded, not interpreted as proof that only model lines changed.'})
        for mode in MODE_LABELS:
            communication = [read_arrays(roots[v]/route/f'communication--{mode}.npz') for v in VARIANTS]
            if communication[0].keys() != communication[1].keys() or any(
                not np.array_equal(communication[0][key], communication[1][key], equal_nan=True) for key in communication[0]
            ):
                raise ValueError(f'Communication realization mismatch: {route}/{mode}')
        for controller, mode in itertools.product(CONTROLLERS, MODE_LABELS):
            key = (controller, 'mujoco_rigid_body', mode)
            arrays = {v: loaded[v, route, *key] for v in VARIANTS}
            steps = min(len(a['inputs']) for a in arrays.values())
            if not np.array_equal(arrays['lag']['car'][:steps+1], arrays['inner_loop']['car'][:steps+1]):
                raise ValueError('Car truth differs within the common prefix')
            pair = dict(route=route, controller=controller, plant=key[1], information_mode=mode,
                        common_prefix_steps=steps, common_prefix_duration_s=steps*new['config']['dt'])
            for variant in VARIANTS:
                row = next(r for r in runs if (r['variant'], r['route'], r['controller'], r['information_mode']) == (variant, route, controller, mode))
                pair.update({f'{variant}_{k}': row[k] for k in ('completed', 'executed_steps', 'requested_steps')})
                metrics = prefix_metrics(arrays[variant], reports[variant, route]['config'], steps)
                metrics.update({f'one_step_{k}': v for k, v in one_step_errors(arrays[variant], steps).items()})
                pair.update({f'{variant}_prefix_{k}': v for k, v in metrics.items()})
            pairs.append(pair)
    return runs, pairs, reports, loaded, evidence, source_differences


def check_legacy_regression(directory, baseline_directory):
    folder = directory/'legacy-regression'
    path = folder/'summary.json'
    if not path.exists():
        return {'available': False}
    report = read_json(path)
    if len(report['results']) != 1:
        raise ValueError('Expected one archived legacy regression run')
    result = report['results'][0]
    key = run_key(result)
    if key != ('framing_region', 'mujoco_rigid_body', 'current_state_cv') or report['config']['scenario'] != 'team_route':
        raise ValueError('Unexpected regression condition')
    if report['config']['tracking_mpc'].get('prediction_model', 'attitude_lag') != 'attitude_lag':
        raise ValueError('Legacy regression did not use the old predictor')
    name = '--'.join(key)
    actual, expected = read_arrays(folder/f'{name}.npz'), read_arrays(baseline_directory/'team_route'/f'{name}.npz')
    fields = ('drone', 'inputs', 'quaternion_wxyz', 'drone_predictions', 'car_predictions')
    for field in fields:
        if not np.array_equal(actual[field], expected[field], equal_nan=True):
            raise ValueError(f'Legacy regression is not bitwise identical: {field}')
    return {'available': True, 'bitwise_identical': True, 'checked_arrays': list(fields),
            'executed_steps': len(actual['inputs']), 'summary_sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


def write_report(directory, baseline_directory, runs, pairs, counts, regression):
    lines = ['# Inner-loop-aware MPC versus prior attitude-lag MPC', '',
             f"Completed requested runs: prior lag {counts['lag']['completed']}/{counts['lag']['runs']}; inner-loop aware {counts['inner_loop']['completed']}/{counts['inner_loop']['runs']}.", '',
             'Both variants use the same soft outer region, objectives, camera/target geometry, physical plant, command limits, initial state and communication realization. '
             'Neither variant has a braking reserve. The candidate changes the predictor to the 13-state inner-loop model with its frozen five substeps, '
             'including current body angular velocity and the current persistent yaw-reference state. The prior predictor has nine states and the previously fixed attitude-lag time constant.', '',
             '## Common-prefix quality comparisons', '',
             'L = prior lag; I = inner-loop aware. Quality metrics below use the shorter observed duration of each pair, including initialization. '
             'Completion is reported separately; stopped trajectories are retained. Oracle means perfect lookahead, not a communication implementation.', '',
             '| Route | Objective | Information | L steps | I steps | Common duration [s] | Box outside L / I [%] | Preferred-region RMS L / I [m] | Area error RMS L / I |',
             '|---|---|---|---:|---:|---:|---:|---:|---:|']
    for p in pairs:
        pair = lambda field, digits: f"{format_number(p['lag_prefix_'+field], digits)} / {format_number(p['inner_loop_prefix_'+field], digits)}"
        lines.append(f"| {p['route']} | {LABELS[p['controller']]} | {MODE_LABELS[p['information_mode']]} | "
                     f"{p['lag_executed_steps']}/{p['lag_requested_steps']} | {p['inner_loop_executed_steps']}/{p['inner_loop_requested_steps']} | "
                     f"{p['common_prefix_duration_s']:g} | {pair('box_out_pct', 1)} | {pair('preferred_region_rms_m', 3)} | {pair('area_relative_error_rms', 3)} |")
    lines += ['', '## Full observed coverage, timing and one-step prediction error', '',
              'Each row below uses that controller’s own executed trajectory and commands. These are not errors on a common state/input sequence: '
              'the controllers choose different actions and may cover different durations. Common-prefix versions are also saved in the comparison CSV. '
              'Independent predefined-command prediction validation is a separate experiment.', '',
              'One-step error compares the saved prediction at stage 1 with the next actual MuJoCo state. Position/velocity RMSE are RMS vector norms. '
              'Yaw error is wrapped to [-pi,pi]; full attitude error uses the rotation geodesic. Timing includes all attempted solves, including a final rejected solve if present.', '',
              '| Route | Objective | Information | Model | Steps | Duration [s] | Box outside [%] | Min altitude [m] | Max outer distance [m] | Velocity error RMS [m/s] | Max vertical-velocity error [m/s] | Yaw error RMS [deg] | Solve p95 [ms] |',
              '|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for r in runs:
        lines.append(f"| {r['route']} | {LABELS[r['controller']]} | {MODE_LABELS[r['information_mode']]} | {r['variant']} | "
                     f"{r['executed_steps']}/{r['requested_steps']} | {r['observed_duration_s']:g} | {r['observed_box_out_pct']:.1f} | "
                     f"{r['observed_min_altitude_m']:.3f} | {r['observed_outer_max_euclidean_violation_m']:.3f} | "
                     f"{format_number(r['one_step_velocity_vector_rmse_mps'], 5)} | {format_number(r['one_step_vertical_velocity_max_abs_mps'], 5)} | "
                     f"{format_number(r['one_step_yaw_wrapped_rmse_deg'], 4)} | {format_number(r['solve_p95_ms'], 1)} |")
    lines += ['', '## Verification and scope', '',
              'The physical XML, plant implementation, communication/scenario/state/target-geometry sources and dependency lock match by hash. '
              'All configuration outside the predictor selection/substeps matches after normalizing condition-list order. Communication arrays match exactly. '
              'Other source differences are listed in `comparison.json`; hash comparison does not prove the changed lines contain only predictor work.', '']
    if regression.get('available'):
        lines += [f"The legacy region/current-state-CV regression reproduces all {regression['executed_steps']} executed steps bitwise in realized states, inputs, quaternions, drone predictions and car predictions.", '']
    lines += ['This is an offline simulation: physics waits for optimization. Higher accuracy does not establish real-time feasibility, computation-delay robustness, '
              'recursive feasibility, or physical safety. The inner-loop state is assumed exactly available in simulation.', '',
              f'Baseline archive: `{baseline_directory}`. Outputs: `comparison.json/.csv/.md`, `runs.csv`, `completion.png/.pdf`, '
              '`common-prefix-quality.png/.pdf`, and `region-current-trajectories.png/.pdf`. Every figure retains partial-run coverage.', '']
    (directory/'comparison.md').write_text('\n'.join(lines))


def plot_results(directory, runs, pairs, reports, loaded):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    colors = {'lag': '#856b88', 'inner_loop': '#287f79'}
    conditions = list(itertools.product(CONTROLLERS, MODE_LABELS))
    compact = {'framing_fixed': 'Fixed', 'framing_region': 'Region', 'framing_region_area': 'Area'}
    modes = {'current_state_cv': 'CV', 'delayed_state_cv': 'Delay', 'perfect_lookahead': 'Oracle'}
    labels = [compact[c]+'\n'+modes[m] for c, m in conditions]
    fig, axes = plt.subplots(2, 1, figsize=(12, 6.6), layout='constrained')
    for row, route in enumerate(ROUTES):
        ax = axes[row]
        for j, variant in enumerate(VARIANTS):
            selected = [next(r for r in runs if (r['variant'], r['route'], r['controller'], r['information_mode']) == (variant, route, c, m)) for c, m in conditions]
            bars = ax.bar(np.arange(len(conditions))+(j-.5)*.36, [r['observed_duration_s'] for r in selected], .36,
                          color=colors[variant], label=VARIANT_LABELS[variant])
            for bar, result in zip(bars, selected):
                if not result['completed']: bar.set_hatch('//')
        duration = reports['inner_loop', route]['config']['duration_s']
        ax.axhline(duration, color='#777777', lw=.8, ls=':')
        ax.set(xticks=np.arange(len(conditions)), xticklabels=labels, ylabel='Executed duration [s]',
               title=route.replace('_', ' '), ylim=(0, duration*1.13)); ax.grid(axis='y', alpha=.18); ax.set_axisbelow(True)
    handles = [Patch(facecolor=colors[v], label=VARIANT_LABELS[v]) for v in VARIANTS]
    handles.append(Patch(facecolor='white', edgecolor='#555555', hatch='//', label='Stopped before requested duration'))
    fig.legend(handles=handles, loc='outside lower center', ncol=3, frameon=False, fontsize=9)
    fig.suptitle('Closed-loop completion is reported separately from quality', fontsize=13)
    fig.savefig(directory/'completion.png', dpi=180); fig.savefig(directory/'completion.pdf'); plt.close(fig)
    fields = [('box_out_pct', 'Whole car outside FOV [%]'), ('preferred_region_rms_m', 'Distance to preferred region RMS [m]'),
              ('area_relative_error_rms', 'Relative area error RMS')]
    fig, axes = plt.subplots(2, 3, figsize=(15, 8), layout='constrained')
    for row, route in enumerate(ROUTES):
        selected = [next(p for p in pairs if (p['route'], p['controller'], p['information_mode']) == (route, c, m)) for c, m in conditions]
        duration_labels = [label+f"\n{p['common_prefix_duration_s']:g}s" for label, p in zip(labels, selected)]
        for col, (field, ylabel) in enumerate(fields):
            ax = axes[row, col]
            for j, variant in enumerate(VARIANTS):
                values = [p[variant+'_prefix_'+field] for p in selected]
                if any(value is None for value in values):
                    raise ValueError('Quality plot requires valid metrics; inspect comparison table for invalid-depth runs')
                ax.bar(np.arange(len(conditions))+(j-.5)*.36, values, .36, color=colors[variant])
            ax.set(xticks=np.arange(len(conditions)), xticklabels=duration_labels, ylabel=ylabel, title=route.replace('_', ' '))
            ax.tick_params(axis='x', labelsize=7); ax.grid(axis='y', alpha=.18); ax.set_axisbelow(True)
            if ax.get_ylim()[1] <= .06: ax.set_ylim(0, .1)
    fig.legend(handles=handles[:2], loc='outside lower center', ncol=2, frameon=False, fontsize=9)
    fig.suptitle('Closed-loop quality on pairwise common prefixes\nTime labels show each matched interval; trajectories and commands differ between models', fontsize=13)
    fig.savefig(directory/'common-prefix-quality.png', dpi=180); fig.savefig(directory/'common-prefix-quality.pdf'); plt.close(fig)
    key = ('team_route', 'framing_region', 'mujoco_rigid_body', 'current_state_cv')
    dt = reports['inner_loop', key[0]]['config']['dt']
    duration = reports['inner_loop', key[0]]['config']['duration_s']
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True, layout='constrained')
    figure_cases = []
    for variant in VARIANTS:
        arrays = loaded[variant, *key]
        steps = len(arrays['inputs']); time = np.arange(steps+1)*dt
        yaw_error = arrays['drone_predictions'][:, 6, 1]-arrays['drone'][1:, 6]
        yaw_error = np.rad2deg(np.arctan2(np.sin(yaw_error), np.cos(yaw_error)))
        for ax, times, values in zip(axes, (time, time, time[1:]), (arrays['drone'][:, 2], arrays['drone'][:, 5], yaw_error)):
            ax.plot(times, values, color=colors[variant], ls='--' if variant == 'lag' else '-', lw=1.7)
            if steps*dt < duration:
                ax.axvline(steps*dt, color=colors[variant], ls=':', lw=.9)
                if len(times): ax.plot(times[-1], values[-1], 'x', color=colors[variant], ms=7)
        figure_cases.append({'variant': variant, 'executed_steps': steps, 'observed_duration_s': steps*dt})
    axes[0].axhline(2., color='#a35447', lw=.8); axes[0].set_ylabel('Actual world altitude [m]')
    axes[1].axhline(0., color='#777777', lw=.8); axes[1].set_ylabel('Actual vertical speed [m/s]')
    axes[2].axhline(0., color='#777777', lw=.8); axes[2].set_ylabel('One-step yaw error [deg]')
    axes[2].text(.015, .96, 'Predicted minus next actual yaw; plotted at the target sample time', transform=axes[2].transAxes, va='top', fontsize=9)
    for ax in axes:
        ax.set_xlim(0, duration); ax.grid(alpha=.18); ax.margins(y=.15)
    axes[-1].set_xlabel('Simulation time [s]')
    handles = [Line2D([], [], color=colors[v], ls='--' if v == 'lag' else '-', label=VARIANT_LABELS[v]) for v in VARIANTS]
    handles.append(Line2D([], [], color='#555555', marker='x', ls=':', label='Stopped run / stop time'))
    fig.legend(handles=handles, loc='outside lower center', ncol=3, frameon=False, fontsize=9)
    fig.suptitle('Region objective / current-state CV / team route\nEach controller follows its own realized trajectory; partial runs are not extended', fontsize=12)
    fig.savefig(directory/'region-current-trajectories.png', dpi=180); fig.savefig(directory/'region-current-trajectories.pdf'); plt.close(fig)
    return figure_cases


def summarize(directory, baseline_directory):
    runs, pairs, reports, loaded, evidence, source_differences = load_study(directory, baseline_directory)
    regression = check_legacy_regression(directory, baseline_directory)
    counts = {variant: {'runs': sum(r['variant'] == variant for r in runs),
                        'completed': sum(r['variant'] == variant and r['completed'] for r in runs)} for variant in VARIANTS}
    figure_cases = plot_results(directory, runs, pairs, reports, loaded)
    record = {'scope': 'Matched inner-loop-aware versus lag MPC; common-prefix quality and separate full observed metrics.',
              'counts': counts, 'baseline_directory': str(baseline_directory), 'summary_files': evidence,
              'checks': {'complete_matrices': True, 'matched_configs_after_list_order_normalization': True,
                         'strict_physical_and_communication_source_hashes_identical': True,
                         'communication_arrays_identical': True, 'reported_metrics_recomputed': True,
                         'one_step_errors_from_stage1_and_next_actual_state': True},
              'strict_source_files': list(STRICT_SOURCES), 'other_source_differences': source_differences,
              'legacy_regression': regression, 'region_current_figure_coverage': figure_cases,
              'summary_script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              'shared_helpers_sha256': hashlib.sha256(Path(__file__).with_name('summarize_outer_feasibility.py').read_bytes()).hexdigest(),
              'pairs': pairs, 'runs': runs}
    write_json = lambda path, value: path.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')
    write_json(directory/'comparison.json', record)
    write_csv(directory/'comparison.csv', pairs); write_csv(directory/'runs.csv', runs)
    write_report(directory, baseline_directory, runs, pairs, counts, regression)
    print(json.dumps({'directory': str(directory), 'counts': counts, 'pairs': len(pairs), 'legacy_regression': regression}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--baseline', type=Path, default=ROOT/'results/outer-feasibility-20261208/soft')
    args = parser.parse_args()
    summarize(args.directory, args.baseline)
