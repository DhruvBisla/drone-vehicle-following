"""Build comparisons from saved matched framing studies, retaining failed runs."""
import argparse
import csv
import json
import os
from pathlib import Path

import numpy as np
from drone_following.framing_metrics import evaluate_framing

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR', str(ROOT/'.cache/matplotlib'))
os.environ['MPLBACKEND'] = 'Agg'
CONTROLLERS = ('framing_fixed', 'framing_region', 'framing_region_area')
LABELS = {'framing_fixed': 'Fixed reference', 'framing_region': 'Region', 'framing_region_area': 'Region + area'}


def box_loss(arrays, cfg):
    limits = np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'], cfg['mpc']['fov_v_deg']])/2)
    inside = (arrays['car_corner_depth'] > 1e-6) & np.all(np.abs(arrays['car_corner_uv']) <= limits, axis=2)
    return float(np.mean(~np.all(inside, axis=1)))


def summarize(directory):
    rows, comparisons = [], []
    for group in ('straight_nominal', 'straight_recovery', 'team_route', 'smooth_lane_change'):
        folder = directory/group
        report = json.loads((folder/'summary.json').read_text())
        cfg = report['config']
        expected = {(c, m) for c in cfg['controllers'] for m in cfg['information_modes']}
        actual = {(r['controller'], r['information_mode']) for r in report['results']}
        if actual != expected or len(actual) != len(report['results']):
            raise ValueError(f'Incomplete matrix: {group}')
        loaded = {}
        for result in report['results']:
            name = '--'.join(result[k] for k in ('controller', 'plant', 'information_mode'))
            with np.load(folder/f'{name}.npz', allow_pickle=False) as data:
                arrays = {k: data[k].copy() for k in data.files}
            loaded[result['controller'], result['information_mode']] = arrays
            recomputed = evaluate_framing(arrays, cfg)
            for key, value in recomputed.items():
                if isinstance(value, (int, float)) and not np.isclose(value, result[key], atol=1e-12, rtol=1e-10):
                    raise ValueError(f'Metric disagrees: {name}/{key}')
            logs = json.loads((folder/f'{name}-diagnostics.json').read_text())
            accepted = [r['solver'] for r in logs if r['solver']['accepted']]
            rows.append(dict(group=group, controller=result['controller'], information=result['information_mode'],
                             completed=result['completed'], steps=result['executed_steps'], requested_steps=result['requested_steps'],
                             box_out_pct=100*box_loss(arrays, cfg),
                             preferred_region_rms_m=result['framing_preferred_region_distance_rms_m'],
                             preferred_region_out_pct=100*result['framing_preferred_region_outside_fraction'],
                             outer_region_out_pct=100*result['framing_outer_region_outside_fraction'],
                             outer_region_max_violation_m=result['framing_outer_region_max_violation_m'],
                             center_image_rms=result['framing_center_image_rms_fov_normalized'],
                             area_relative_error_rms=result['framing_area_relative_error_rms_valid_only'],
                             area_valid_pct=100*result['framing_area_valid_fraction'],
                             center_standoff_rmse_m=result['framing_center_standoff_rmse_m'],
                             ground_min_distance_m=result['minimum_distance_m'],
                             ground_distance_violation_pct=100*result['distance_violation_fraction'],
                             command_jerk_rms_mps3=result['command_jerk_rms_mps3'],
                             solve_p95_ms=result['solve_ms_p95'], deadline_miss_pct=100*result['solve_deadline_exceedance_fraction'],
                             predicted_region_slack_max_m=max((r['prediction_region_slack_max_m'] for r in accepted if r['prediction_region_slack_max_m'] is not None), default=None)))
        for mode in cfg['information_modes']:
            prefix = min(len(loaded[c, mode]['inputs']) for c in cfg['controllers'])
            common = {}
            for controller in cfg['controllers']:
                original = loaded[controller, mode]
                step_keys = {'inputs', 'car_predictions', 'future_car_truth', 'drone_predictions'}
                arrays = {k: v[:prefix if k in step_keys else prefix+1].copy() for k, v in original.items()}
                common[controller] = dict(evaluate_framing(arrays, cfg), box_out_fraction=box_loss(arrays, cfg))
            comparisons.append({'group': group, 'information': mode, 'common_prefix_steps': prefix,
                                'common_prefix_duration_s': prefix*cfg['dt'],
                                'requested_steps': round(cfg['duration_s']/cfg['dt']), 'metrics': common})
    (directory/'comparison.json').write_text(json.dumps(rows, indent=2, allow_nan=False)+'\n')
    (directory/'common-prefix.json').write_text(json.dumps(comparisons, indent=2, allow_nan=False)+'\n')
    with (directory/'comparison.csv').open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    lines = ['# Matched following-region and image-area study', '',
             'All variants share the camera, target center, reference pose, outer region, whole-box visibility, '
             'attitude model, plant, input limits, initial state, velocity/image-motion regularizers and weights. '
             'The region variant replaces only the fixed position penalty; the area variant additionally adds weight 1 '
             'on relative local ellipsoid-area error. Area is evaluated with physical depth, separately from the guarded optimizer surrogate.', '',
             'Every row includes initialization. Partial runs are retained; compare common-duration metrics in '
             '`common-prefix.json` if completion differs. Standoff is measured to the car center; separation remains '
             'measured to the ground-reference point. Fixed-offset error alone is not the region task objective.', '',
             '| Group | Information | Objective | Steps | Box outside | Region distance RMS [m] | Relative area error RMS | Outer region outside | Center standoff RMSE [m] |',
             '|---|---|---|---:|---:|---:|---:|---:|---:|']
    for r in rows:
        area = 'n/a' if r['area_relative_error_rms'] is None else f"{r['area_relative_error_rms']:.3f}"
        lines.append(f"| {r['group']} | {r['information']} | {LABELS[r['controller']]} | {r['steps']}/{r['requested_steps']} | "
                     f"{r['box_out_pct']:.1f}% | {r['preferred_region_rms_m']:.3f} | {area} | {r['outer_region_out_pct']:.1f}% | {r['center_standoff_rmse_m']:.3f} |")
    lines += ['', 'The two maneuver-route processes and short checks overlapped on a shared desktop. '
              'Timing is descriptive solve/validation time, not a real-time benchmark. Simulated physics waits '
              'for optimization; no compute-delay robustness or physical safety guarantee is established.', '',
              'Configuration: `configs/framing_objectives.json`; nominal consistency check: '
              '`configs/framing_nominal_check.json`. Geometry/model assumptions and reproduction commands '
              'are documented in `docs/framing-objectives.md`.', '']
    (directory/'README.md').write_text('\n'.join(lines))
    plot(rows, comparisons, directory)
    print(f'Saved {len(rows)} results, common-prefix comparisons and figures in {directory}')


def plot(rows, comparisons, directory):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    modes = ('current_state_cv', 'delayed_state_cv', 'perfect_lookahead')
    colors = ('#647e95', '#b68549', '#388c82')
    fields = [('box_out_pct', 'Car box outside FOV [%]'),
              ('preferred_region_rms_m', 'Distance to preferred region RMS [m]'),
              ('area_relative_error_rms', 'Relative ellipse-area error RMS')]
    fig, axes = plt.subplots(2, 3, figsize=(12, 7), layout='constrained')
    for row, group in enumerate(('team_route', 'smooth_lane_change')):
        prefixes = {mode: next(c for c in comparisons if c['group'] == group and c['information'] == mode) for mode in modes}
        for col, (metric, ylabel) in enumerate(fields):
            ax = axes[row, col]
            plotted_values = []
            for j, controller in enumerate(CONTROLLERS):
                selected = [next(r for r in rows if r['group'] == group and r['controller'] == controller and r['information'] == mode) for mode in modes]
                metric_key = {'box_out_pct': 'box_out_fraction', 'preferred_region_rms_m': 'framing_preferred_region_distance_rms_m',
                              'area_relative_error_rms': 'framing_area_relative_error_rms_valid_only'}[metric]
                values = [prefixes[mode]['metrics'][controller][metric_key]*(100 if metric == 'box_out_pct' else 1) for mode in modes]
                plotted_values.extend(values)
                bars = ax.bar(np.arange(3)+(j-1)*.25, values, .25,
                              color=colors[j], label=LABELS[controller])
                for bar, r in zip(bars, selected):
                    if not r['completed']: bar.set_hatch('//')
            time_labels = [label+f"\n{prefixes[mode]['common_prefix_duration_s']:g} s" for label, mode in zip(('Current CV', 'Delayed CV', 'Oracle'), modes)]
            ax.set(xticks=range(3), xticklabels=time_labels, ylabel=ylabel,
                   title=group.replace('_', ' '))
            top = max(plotted_values)
            ax.set_ylim(0, max(.1, top*1.18))
            if top == 0: ax.text(.5, .5, 'No sampled losses', transform=ax.transAxes, ha='center', color='#555555')
            ax.grid(axis='y', alpha=.2); ax.set_axisbelow(True); ax.tick_params(axis='x', labelsize=9)
    handles = [Patch(facecolor=color, label=LABELS[controller]) for controller, color in zip(CONTROLLERS, colors)]
    handles.append(Patch(facecolor='white', edgecolor='#333333', hatch='//', label='Stopped before 18 s'))
    fig.legend(handles=handles, loc='outside lower center', ncol=4, frameon=False)
    fig.suptitle('Following-region and image-size objectives\nCommon duration within each condition; completion reported separately')
    fig.savefig(directory/'comparison.png', dpi=180); fig.savefig(directory/'comparison.pdf'); plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    summarize(parser.parse_args().directory)
