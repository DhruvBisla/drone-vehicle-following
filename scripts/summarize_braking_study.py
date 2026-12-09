"""Compare vertical reserve variants using common-duration quality metrics.

An absent guard is evaluated post hoc; a soft guard is checked against its
recorded stage slack. Completion and full observed trajectories are separate.
No safety or recursive-feasibility claim is made. Custom studies require their
own output prefix so prior result reports remain intact.
"""
import argparse
from copy import deepcopy
import hashlib
import itertools
import json
from pathlib import Path
import re

import numpy as np

from summarize_outer_feasibility import (CONTROLLERS, LABELS, MODE_LABELS, ROOT, ROUTES,
                                         close, format_number, observed_metrics,
                                         prefix_metrics, read_arrays, read_json,
                                         run_key, write_csv)

DEFAULT_VARIANTS = ('soft', 'soft_braking')
LABELS_VARIANT = {'soft': 'Soft outer', 'soft_braking': 'Soft outer + hard reserve',
                  'soft_braking_penalty': 'Soft outer + penalized reserve'}
GUARD_SOURCE_FILES = {'src/drone_following/tracking_mpc.py', 'src/drone_following/framing.py',
                      'src/drone_following/framing_metrics.py', 'scripts/run_tracking_experiment.py'}
GUARD_CONFIG_KEYS = ('vertical_braking_guard', 'braking_constraint_mode', 'braking_slack_weight')


def variant_label(variant):
    return LABELS_VARIANT.get(variant, variant.replace('_', ' '))


def guard_settings(config):
    guard = config['framing_mpc'].get('vertical_braking_guard')
    if not isinstance(guard, dict) or set(guard) != {'deceleration_mps2', 'altitude_buffer_m'}:
        raise ValueError('Guard requires explicit deceleration and altitude buffer')
    a, b = guard['deceleration_mps2'], guard['altitude_buffer_m']
    if not np.isfinite(a) or a <= 0 or not np.isfinite(b) or b < 0:
        raise ValueError('Guard parameters must be finite, with a > 0 and buffer >= 0')
    return guard


def guard_mode(config):
    settings = config['framing_mpc']
    if settings.get('vertical_braking_guard') is None:
        if settings.get('braking_constraint_mode') == 'soft':
            raise ValueError('Soft reserve mode requires guard settings')
        return None
    guard_settings(config)
    mode = settings.get('braking_constraint_mode', 'hard')
    if mode not in ('hard', 'soft'):
        raise ValueError('Unknown braking constraint mode')
    if mode == 'soft':
        weight = settings.get('braking_slack_weight', 1000.)
        if not np.isfinite(weight) or weight <= 0:
            raise ValueError('Braking slack weight must be positive and finite')
    return mode


def guard_margin(state, guard):
    """Independent NumPy evaluation, including the fixed 0.01 m/s smoothing."""
    altitude, vertical_speed = state[:, 2], state[:, 5]
    down = .5*(np.sqrt(vertical_speed**2+.01**2)-vertical_speed)
    return altitude-2.-guard['altitude_buffer_m']-down**2/(2.*guard['deceleration_mps2'])


def matched_config(config):
    config = deepcopy(config)
    config.pop('description', None)
    for key in GUARD_CONFIG_KEYS:
        config['framing_mpc'].pop(key, None)
    return config


def numerical_sources(report):
    return {key: value for key, value in report['source_sha256'].items()
            if key.startswith('src/') or key in ('scripts/run_tracking_experiment.py',
                                                'models/tracking_quadrotor.xml', 'uv.lock')}


def check_predicted_reserve(arrays, logs, cfg, guard):
    """Check every accepted predicted stage, including the full soft slack list."""
    mode = guard_mode(cfg)
    accepted = [row['solver'] for row in logs if row['solver']['accepted']]
    if len(accepted) != len(arrays['inputs']):
        raise ValueError('Accepted solve count differs from executed actions')
    raw_minima, relaxed_minima, slack_maxima = [], [], []
    for i, solver in enumerate(accepted):
        if mode is None:
            if solver.get('vertical_braking_guard') is not None:
                raise ValueError('Unguarded solver unexpectedly configured a braking guard')
            if solver.get('braking_constraint_mode') is not None or solver.get('prediction_vertical_braking_slack_m') is not None:
                raise ValueError('Unguarded solver unexpectedly reported a reserve policy/slack')
            continue
        if solver.get('vertical_braking_guard') != guard:
            raise ValueError('Solver braking guard disagrees with configuration')
        if solver.get('braking_constraint_mode', 'hard') != mode:
            raise ValueError('Solver braking mode disagrees with configuration')
        predicted = guard_margin(arrays['drone_predictions'][i].T[1:], guard)
        if predicted.shape != (cfg['horizon'],) or not np.isfinite(predicted).all():
            raise ValueError('Invalid predicted reserve shape or values')
        close(predicted.min(), solver['prediction_min_vertical_braking_margin_m'], 'predicted braking margin')
        raw_minima.append(float(predicted.min()))
        if mode == 'soft':
            slack = np.asarray(solver['prediction_vertical_braking_slack_m'], dtype=float)
            if slack.shape != (cfg['horizon'],) or not np.isfinite(slack).all():
                raise ValueError('Soft reserve slack must be a finite N-element list')
            if slack.min() < -cfg['constraint_tolerance']:
                raise ValueError('Soft reserve slack is negative beyond tolerance')
            close(slack.max(), solver['prediction_vertical_braking_slack_max_m'], 'reserve slack maximum')
            close(solver['braking_slack_weight'], cfg['framing_mpc'].get('braking_slack_weight', 1000.), 'reserve slack weight')
            relaxed = predicted+slack
            slack_maxima.append(float(slack.max()))
        else:
            if solver.get('prediction_vertical_braking_slack_m') is not None or solver.get('prediction_vertical_braking_slack_max_m') is not None:
                raise ValueError('Hard reserve solver unexpectedly reported a slack')
            relaxed = predicted
        if relaxed.min() < -cfg['constraint_tolerance']:
            raise ValueError('Accepted prediction violates the configured reserve constraint beyond tolerance')
        relaxed_minima.append(float(relaxed.min()))
    return {'predicted_reserve_min_raw_margin_m': min(raw_minima, default=None),
            'predicted_reserve_min_relaxed_margin_m': min(relaxed_minima, default=None),
            'predicted_reserve_max_slack_m': max(slack_maxima, default=None)}


def load_study(directory, variants=DEFAULT_VARIANTS):
    baseline, candidate = variants
    reports, evidence, source_changes, changes = {}, [], [], []
    for route, variant in itertools.product(ROUTES, variants):
        path = directory/variant/route/'summary.json'
        report = read_json(path)
        cfg = report['config']
        if cfg.get('scenario') != route or cfg['framing_mpc'].get('outer_constraint_mode') != 'soft':
            raise ValueError(f'Configuration does not match directory: {path}')
        expected = set(itertools.product(cfg['controllers'], cfg['plants'], cfg['information_modes']))
        keys = [run_key(result) for result in report['results']]
        if not expected or set(keys) != expected or len(keys) != len(expected):
            raise ValueError(f'Incomplete or duplicate matrix: {path}: {len(keys)}/{len(expected)}')
        if set(cfg['controllers']) != set(CONTROLLERS) or set(cfg['information_modes']) != set(MODE_LABELS) or cfg['plants'] != ['mujoco_rigid_body']:
            raise ValueError('Require the three framing objectives, three information modes and MuJoCo plant')
        guard_mode(cfg)
        if variant == candidate:
            guard_settings(cfg)
        reports[variant, route] = report
        evidence.append({'path': str(path.relative_to(directory)), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
    for route in ROUTES:
        original, guarded = [reports[variant, route] for variant in variants]
        if matched_config(original['config']) != matched_config(guarded['config']):
            raise ValueError(f'Configuration differs beyond reserve settings: {route}')
        old_guard = original['config']['framing_mpc'].get('vertical_braking_guard')
        new_guard = guard_settings(guarded['config'])
        old_mode, new_mode = guard_mode(original['config']), guard_mode(guarded['config'])
        if old_guard is not None and old_guard != new_guard:
            raise ValueError('Existing reserve formula changed in this comparison')
        if (old_mode, new_mode) not in ((None, 'hard'), ('hard', 'soft')):
            raise ValueError('Compare absent vs hard reserve, or hard vs soft reserve')
        changes.append({'route': route, 'baseline_mode': old_mode, 'candidate_mode': new_mode,
                        'guard': new_guard, 'candidate_slack_weight': guarded['config']['framing_mpc'].get('braking_slack_weight', 1000.) if new_mode == 'soft' else None})
        old_source, new_source = numerical_sources(original), numerical_sources(guarded)
        if old_source.keys() != new_source.keys():
            raise ValueError('Numerical source file set changed')
        changed = sorted(key for key in old_source if old_source[key] != new_source[key])
        if set(changed)-GUARD_SOURCE_FILES:
            raise ValueError(f'Unexpected numerical source changes: {set(changed)-GUARD_SOURCE_FILES}')
        source_changes.append({'route': route, 'changed_files': changed,
                               'scope': 'Declared reserve implementation files may differ; all other numerical sources match. Hash comparison does not prove the changed lines contain only reserve logic.'})
        for mode in original['config']['information_modes']:
            arrays = [read_arrays(directory/variant/route/f'communication--{mode}.npz') for variant in variants]
            if arrays[0].keys() != arrays[1].keys() or any(not np.array_equal(arrays[0][key], arrays[1][key], equal_nan=True) for key in arrays[0]):
                raise ValueError(f'Communication histories differ: {route}/{mode}')
    if any({k: v for k, v in changes[0].items() if k != 'route'} != {k: v for k, v in change.items() if k != 'route'} for change in changes[1:]):
        raise ValueError('Reserve comparison settings differ across routes')
    runs, pairs, loaded = [], [], {}
    for route, variant in itertools.product(ROUTES, variants):
        report = reports[variant, route]
        cfg, guard = report['config'], guard_settings(reports[candidate, route]['config'])
        mode = guard_mode(cfg)
        for result in report['results']:
            key, path = run_key(result), directory/variant/route
            name = '--'.join(key)
            arrays, logs = read_arrays(path/f'{name}.npz'), read_json(path/f'{name}-diagnostics.json')
            steps, requested = len(arrays['inputs']), round(cfg['duration_s']/cfg['dt'])
            if result['executed_steps'] != steps or len(arrays['drone']) != steps+1 or len(arrays['car']) != steps+1:
                raise ValueError(f'Execution/state length mismatch: {name}')
            if result['requested_steps'] != requested or result['completed'] != (steps == requested):
                raise ValueError(f'Completion mismatch: {name}')
            margin = guard_margin(arrays['drone'], guard)
            if 'framing_vertical_braking_margin_m' in arrays:
                close(arrays['framing_vertical_braking_margin_m'], margin, 'saved realized reserve margin')
            if mode is not None:
                if 'framing_vertical_braking_margin_m' not in arrays:
                    raise ValueError('Configured reserve is missing its realized margin array')
                close(margin.min(), result['framing_vertical_braking_min_margin_m'], 'minimum realized reserve margin')
                close(np.mean(margin < -1e-5), result['framing_vertical_braking_violation_fraction'], 'realized reserve violation fraction')
            predicted_metrics = check_predicted_reserve(arrays, logs, cfg, guard)
            row = dict(variant=variant, route=route, controller=key[0], plant=key[1], information_mode=key[2],
                       completed=result['completed'], executed_steps=steps, requested_steps=requested,
                       observed_duration_s=steps*cfg['dt'], braking_constraint_mode=mode,
                       braking_slack_weight=cfg['framing_mpc'].get('braking_slack_weight', 1000.) if mode == 'soft' else None,
                       margin_evaluation='post_hoc' if mode is None else 'configured_reserve',
                       observed_guard_min_margin_m=float(margin.min()),
                       observed_guard_violation_pct=100*float(np.mean(margin < -1e-5)),
                       observed_min_vertical_speed_mps=float(arrays['drone'][:, 5].min()),
                       observed_max_vertical_speed_mps=float(arrays['drone'][:, 5].max()),
                       **predicted_metrics, **observed_metrics(arrays, result, logs, cfg, 'soft'))
            runs.append(row)
            loaded[variant, route, *key] = {'arrays': arrays, 'guard_margin': margin}
    for route in ROUTES:
        cfg = reports[baseline, route]['config']
        for result in reports[baseline, route]['results']:
            key = run_key(result)
            data = {v: loaded[v, route, *key] for v in variants}
            steps = min(len(d['arrays']['inputs']) for d in data.values())
            if not np.array_equal(data[baseline]['arrays']['car'][:steps+1], data[candidate]['arrays']['car'][:steps+1]):
                raise ValueError(f'True car trajectory mismatch: {route}/{key}')
            pair = dict(route=route, controller=key[0], plant=key[1], information_mode=key[2],
                        common_prefix_steps=steps, common_prefix_duration_s=steps*cfg['dt'])
            for variant in variants:
                row = next(r for r in runs if (r['variant'], r['route'], r['controller'], r['plant'], r['information_mode']) == (variant, route, *key))
                pair.update({f'{variant}_{field}': row[field] for field in ('completed', 'executed_steps', 'requested_steps')})
                metrics = prefix_metrics(data[variant]['arrays'], reports[variant, route]['config'], steps)
                margin = data[variant]['guard_margin'][:steps+1]
                metrics.update(guard_min_margin_m=float(margin.min()), guard_violation_pct=100*float(np.mean(margin < -1e-5)))
                pair.update({f'{variant}_prefix_{field}': value for field, value in metrics.items()})
            pairs.append(pair)
    return runs, pairs, loaded, reports, evidence, source_changes, changes


def write_report(directory, runs, pairs, counts, reports, variants, prefix):
    baseline, candidate = variants
    guard = guard_settings(reports[candidate, ROUTES[0]]['config'])
    candidate_mode = guard_mode(reports[candidate, ROUTES[0]]['config'])
    baseline_mode = guard_mode(reports[baseline, ROUTES[0]]['config'])
    lines = ['# Vertical braking reserve comparison', '',
             f"Completed requested runs: {variant_label(baseline)} {counts[baseline]['completed']}/{counts[baseline]['runs']}; "
             f"{variant_label(candidate)} {counts[candidate]['completed']}/{counts[candidate]['runs']}.", '',
             'Each pair shares the soft outer-region policy and all configuration outside the declared reserve settings. The reserve is', '',
             '`margin = z - 2 m - buffer - smooth_down(vz)^2 / (2 * deceleration)`,', '',
             f"where `smooth_down(vz) = 0.5 * (sqrt(vz^2 + 0.01^2) - vz)`, buffer = {guard['altitude_buffer_m']:g} m, "
             f"and deceleration = {guard['deceleration_mps2']:g} m/s². These are heuristic design values, not measured available braking capability.", '']
    if candidate_mode == 'soft':
        weight = reports[candidate, ROUTES[0]]['config']['framing_mpc'].get('braking_slack_weight', 1000.)
        lines += [f'The baseline enforces `margin >= 0`. The candidate instead enforces `margin + zeta >= 0`, `zeta >= 0`, with one slack per predicted stage, '
                  f'a 1 m normalization and penalty `{weight:g} * (zeta + zeta^2)` per stage. The original physical altitude floor `z >= 2 m` remains hard. '
                  'A negative realized or predicted raw margin is allowed in the penalized candidate and is reported separately from its relaxed-constraint residual.', '']
    else:
        lines += ['The candidate enforces `margin >= 0`. The same margin is evaluated **post hoc** on the baseline, which did not enforce this reserve.', '']
    lines += ['Realized margins include initialization and use world altitude and vertical speed. Physical realization can differ from accepted MPC predictions. '
              'Neither a hard heuristic reserve nor a penalized reserve establishes safety or recursive feasibility.', '',
              '## Common-prefix quality comparisons', '',
              f'B = {variant_label(baseline)}; C = {variant_label(candidate)}. Quality metrics use the shorter observed duration, including initialization. '
              'Completion and step columns retain partial runs.', '',
              '| Route | Objective | Information | B steps | C steps | Common duration [s] | Box outside B / C [%] | Region RMS B / C [m] | Area error RMS B / C | Min margin B / C [m] |',
              '|---|---|---|---:|---:|---:|---:|---:|---:|---:|']
    for pair in pairs:
        value = lambda field, n: f"{format_number(pair[baseline+'_prefix_'+field], n)} / {format_number(pair[candidate+'_prefix_'+field], n)}"
        lines.append(f"| {pair['route']} | {LABELS[pair['controller']]} | {MODE_LABELS[pair['information_mode']]} | "
                     f"{pair[baseline+'_executed_steps']}/{pair[baseline+'_requested_steps']} | {pair[candidate+'_executed_steps']}/{pair[candidate+'_requested_steps']} | "
                     f"{pair['common_prefix_duration_s']:g} | {value('box_out_pct', 1)} | {value('preferred_region_rms_m', 3)} | "
                     f"{value('area_relative_error_rms', 3)} | {value('guard_min_margin_m', 3)} |")
    lines += ['', '## Candidate runs over their full observed duration', '',
              f'These are per-run observations, not baseline differences. `{prefix}-runs.csv` includes both variants, ground/center separation, per-face outer violation, '
              'speed, altitude, depth, full-horizon maximum reserve slack and solver timing.', '',
              '| Route | Objective | Information | Steps | Box outside [%] | Max outer distance [m] | Min altitude [m] | Min vertical speed [m/s] | Min realized margin [m] | Margin below zero [%] | Max predicted slack [m] | Solve p95 [ms] |',
              '|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for row in runs:
        if row['variant'] != candidate:
            continue
        lines.append(f"| {row['route']} | {LABELS[row['controller']]} | {MODE_LABELS[row['information_mode']]} | "
                     f"{row['executed_steps']}/{row['requested_steps']} | {row['observed_box_out_pct']:.1f} | "
                     f"{row['observed_outer_max_euclidean_violation_m']:.3f} | {row['observed_min_altitude_m']:.3f} | "
                     f"{row['observed_min_vertical_speed_mps']:.3f} | {row['observed_guard_min_margin_m']:.3f} | "
                     f"{row['observed_guard_violation_pct']:.1f} | {format_number(row['predicted_reserve_max_slack_m'])} | {format_number(row['solve_p95_ms'], 1)} |")
    lines += ['', 'Margin violations use `< -1e-5 m`. The reserve is a world-altitude heuristic; outer-region distances remain car-center-frame measurements. '
              'Raw reserve margin, reserve slack, and outer-region slack are distinct quantities.', '',
              'Source hashes intentionally differ in declared reserve implementation files. Matching configuration and communication histories and unchanged other numerical sources '
              'are checked. This does not substitute for code review or regression tests. For soft reserves, every accepted N-element slack list is finite, nonnegative within tolerance, '
              'matches the logged maximum and weight, and satisfies the stagewise relaxed prediction inequality.', '',
              'Simulation waits for optimization. Shared-desktop solver timing is descriptive and does not establish real-time or compute-delay robustness.', '',
              f'Prior report prefixes remain intact. Outputs: `{prefix}-comparison.json/.csv/.md`, `{prefix}-runs.csv`, and `{prefix}-trajectories.png/.pdf`. '
              'The figure focuses on region/current-state-CV on the team route.', '']
    (directory/f'{prefix}-comparison.md').write_text('\n'.join(lines))


def plot_focus(directory, loaded, reports, variants, prefix):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    baseline, candidate = variants
    key = ('team_route', 'framing_region', 'mujoco_rigid_body', 'current_state_cv')
    cfg, guard = reports[baseline, key[0]]['config'], guard_settings(reports[candidate, key[0]]['config'])
    fig, axes = plt.subplots(3, 1, figsize=(10.6, 8.2), sharex=True, layout='constrained')
    colors = {baseline: '#856c88', candidate: '#308a79'}
    records = []
    for variant in variants:
        data = loaded[variant, *key]
        arrays, margin = data['arrays'], data['guard_margin']
        time = np.arange(len(arrays['drone']))*cfg['dt']
        values = (arrays['drone'][:, 2], arrays['drone'][:, 5], margin)
        stopped = len(arrays['inputs']) < round(cfg['duration_s']/cfg['dt'])
        records.append({'variant': variant, 'observed_duration_s': float(time[-1]), 'completed': not stopped,
                        'minimum_guard_margin_m': float(margin.min()), 'braking_constraint_mode': guard_mode(reports[variant, key[0]]['config'])})
        for ax, value in zip(axes, values):
            ax.plot(time, value, lw=1.8, color=colors[variant], ls='--' if variant == baseline else '-')
            if stopped:
                ax.plot(time[-1], value[-1], marker='x', color=colors[variant], ms=8, mew=1.8)
                ax.axvline(time[-1], color=colors[variant], ls=':', lw=.9)
    axes[0].axhline(2., color='#aa5144', lw=1.)
    axes[0].axhline(2.+guard['altitude_buffer_m'], color='#aa5144', lw=.9, ls=':')
    axes[0].set_ylabel('World altitude $z$ [m]')
    axes[0].text(.015, .96, f"Floor: 2 m; dotted line: floor + {guard['altitude_buffer_m']:g} m buffer", transform=axes[0].transAxes,
                 va='top', fontsize=9, color='#7a4139')
    axes[1].axhline(0., color='#777777', lw=.8)
    axes[1].set_ylabel('Vertical speed $v_z$ [m/s]')
    axes[1].text(.015, .96, 'Negative = descending', transform=axes[1].transAxes, va='top', fontsize=9, color='#555555')
    axes[2].axhline(0., color='#aa5144', lw=1.)
    axes[2].set_ylabel('Realized raw reserve margin [m]')
    note = ('Baseline margin is post hoc; baseline did not enforce the reserve' if guard_mode(cfg) is None else
            'Candidate penalizes reserve deficits; raw margin may be negative')
    axes[2].text(.015, .96, note, transform=axes[2].transAxes, va='top', fontsize=9, color='#555555')
    axes[-1].set_xlabel('Simulation time [s]')
    for ax in axes:
        ax.set_xlim(0, cfg['duration_s'])
        ax.grid(alpha=.18)
        ax.margins(y=.15)
    handles = [Line2D([], [], color=colors[baseline], ls='--', label=variant_label(baseline)),
               Line2D([], [], color=colors[candidate], label=variant_label(candidate)),
               Line2D([], [], color='#555555', ls=':', marker='x', label='Stopped run / stop time')]
    fig.legend(handles=handles, loc='outside lower center', ncol=3, frameon=False, fontsize=9)
    fig.suptitle('Vertical reserve comparison: region objective / current-state CV / team route\nRealized trajectories; both variants retain the same soft outer-region policy', fontsize=12)
    fig.savefig(directory/f'{prefix}-trajectories.png', dpi=180)
    fig.savefig(directory/f'{prefix}-trajectories.pdf')
    plt.close(fig)
    return {'route': key[0], 'controller': key[1], 'plant': key[2], 'information_mode': key[3],
            'guard_formula_evaluation': 'Independent NumPy formula on actual world z and vz; absent-guard values are post hoc.', 'runs': records}


def summarize(directory, baseline='soft', candidate='soft_braking', prefix='braking'):
    variants = (baseline, candidate)
    if baseline == candidate or any(re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]*', value) is None for value in (*variants, prefix)):
        raise ValueError('Use distinct directory names and a simple filename prefix')
    if variants != DEFAULT_VARIANTS and prefix == 'braking':
        raise ValueError('Custom comparison requires a separate --prefix to preserve braking-* outputs')
    target = directory/f'{prefix}-comparison.json'
    if target.exists():
        prior = read_json(target)
        if set(prior['counts']) != set(variants):
            raise ValueError('This output prefix already belongs to another comparison')
    runs, pairs, loaded, reports, evidence, source_changes, changes = load_study(directory, variants)
    counts = {variant: {'runs': sum(row['variant'] == variant for row in runs),
                        'completed': sum(row['variant'] == variant and row['completed'] for row in runs)} for variant in variants}
    figure = plot_focus(directory, loaded, reports, variants, prefix)
    record = {'scope': 'Vertical reserve variant comparison; pairwise quality uses common duration.',
              'baseline': baseline, 'candidate': candidate, 'output_prefix': prefix,
              'counts': counts, 'checks': {'complete_matrices': True, 'matched_configs_except_declared_reserve_change': True,
                                          'identical_communication_histories': True, 'reported_metrics_recomputed': True,
                                          'guard_formula_independently_recomputed': True, 'full_stage_slack_logs_checked': True},
              'configuration_differences': changes, 'summary_files': evidence, 'numerical_source_differences': source_changes,
              'summary_script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              'shared_summary_helpers_sha256': hashlib.sha256(Path(__file__).with_name('summarize_outer_feasibility.py').read_bytes()).hexdigest(),
              'trajectory_figure': figure, 'pairs': pairs, 'runs': runs}
    target.write_text(json.dumps(record, indent=2, allow_nan=False)+'\n')
    write_csv(directory/f'{prefix}-comparison.csv', pairs)
    write_csv(directory/f'{prefix}-runs.csv', runs)
    write_report(directory, runs, pairs, counts, reports, variants, prefix)
    print(json.dumps({'directory': str(directory), 'prefix': prefix, 'counts': counts, 'pairs': len(pairs)}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--baseline', default='soft')
    parser.add_argument('--candidate', default='soft_braking')
    parser.add_argument('--prefix', default='braking')
    args = parser.parse_args()
    summarize(args.directory, args.baseline, args.candidate, args.prefix)
