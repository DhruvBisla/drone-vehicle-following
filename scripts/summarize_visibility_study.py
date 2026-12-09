"""Summarize matched point/box experiments from saved state and solver logs.

No optimizer or physics is run here. Bounding-rectangle area is not silhouette
area. Timing is descriptive, not a benchmark or a real-time guarantee.
"""
import argparse
import csv
import json
import os
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR', str(ROOT/'.cache/matplotlib'))
os.environ['MPLBACKEND'] = 'Agg'


def summarize(directory):
    rows = []
    for route in ('team_route', 'smooth_lane_change'):
        folder = directory/route
        report = json.loads((folder/'summary.json').read_text())
        cfg = report['config']
        expected = {(c, m) for c in cfg['controllers'] for m in cfg['information_modes']}
        actual = {(r['controller'], r['information_mode']) for r in report['results']}
        if expected != actual or len(actual) != len(report['results']):
            raise ValueError(f'Incomplete or duplicate run matrix: {folder}')
        for result in report['results']:
            stem = '--'.join(result[k] for k in ('controller', 'plant', 'information_mode'))
            logs = json.loads((folder/f'{stem}-diagnostics.json').read_text())
            accepted = [r['solver'] for r in logs if r['solver']['accepted']]
            with np.load(folder/f'{stem}.npz', allow_pickle=False) as arrays:
                fov = np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'], cfg['mpc']['fov_v_deg']])/2)
                depth = arrays['car_corner_depth']
                uv = arrays['car_corner_uv']
                visible = np.all((depth > 1e-6) & np.all(np.abs(uv) <= fov, axis=2), axis=1)
                box_loss = float(np.mean(~visible))
                if not np.isclose(box_loss, result['car_box_out_of_physical_fov_fraction'], atol=1e-12):
                    raise ValueError(f'Saved visibility metric mismatch: {stem}')
                positive = np.all(depth > 1e-6, axis=1)
                area = np.prod(np.ptp(uv[positive], axis=1)/(2*fov), axis=1)
                margin = 1-np.max(np.abs(uv[positive])/fov, axis=(1, 2))
            row = dict(route=route, controller=result['controller'], information=result['information_mode'],
                       completed=result['completed'], steps=result['executed_steps'],
                       box_out_pct=100*box_loss, point_out_pct=100*result['out_of_physical_fov_fraction'],
                       standoff_rmse_m=result['standoff_rmse_m'], min_distance_m=result['minimum_distance_m'],
                       distance_violation_pct=100*result['distance_violation_fraction'],
                       projected_bbox_area_pct=float(100*np.mean(area)) if len(area) else None,
                       min_fov_margin=float(np.min(margin)) if len(margin) else None,
                       solve_p95_ms=result['solve_ms_p95'], deadline_miss_pct=100*result['solve_deadline_exceedance_fraction'])
            for key in ('distance_normalized', 'fov_normalized', 'depth_normalized'):
                row[f'max_{key}_slack'] = max((r['prediction_slack_max'][key] for r in accepted), default=None)
            rows.append(row)
    with (directory/'comparison.csv').open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    (directory/'comparison.json').write_text(json.dumps(rows, indent=2, allow_nan=False)+'\n')
    lines = ['# Whole-car visibility ablation', '',
             'Same attitude-aware model, cost, weights, plant, camera, initial state, route and information. '
             'Only FOV/depth constrained geometry changes from a ground-reference point to eight car-box corners. '
             'All rates include initialization; 180 steps correspond to 181 state samples. '
             'Failed runs remain in the table; partial scores are not full-duration comparisons.', '',
             '| Route | Information | Constraint | Steps | Box outside | Point outside | Standoff RMSE [m] | Min distance [m] | Distance violation | Solve p95 [ms] |',
             '|---|---|---|---:|---:|---:|---:|---:|---:|---:|']
    for row in rows:
        label = '8 corners' if row['controller'].endswith('_box') else 'point'
        lines.append(f"| {row['route']} | {row['information']} | {label} | {row['steps']}/180 | "
                     f"{row['box_out_pct']:.1f}% | {row['point_out_pct']:.1f}% | {row['standoff_rmse_m']:.3f} | "
                     f"{row['min_distance_m']:.3f} | {row['distance_violation_pct']:.1f}% | {row['solve_p95_ms']:.1f} |")
    lines += ['', 'Full numeric details, shared slack maxima, unclipped projected bounding-rectangle area, '
              'minimum physical FOV margin and deadline misses are in `comparison.csv`. '
              'Area is a geometric bounding rectangle, not an ellipsoid silhouette, image measurement or detection confidence.', '',
              'The two route processes overlapped on a shared desktop. Timing includes solve/validation only; '
              'it is not an isolated benchmark. Constraints are soft and model-based: no robust visibility, '
              'separation, collision-avoidance or real-time guarantee is implied.', '']
    (directory/'README.md').write_text('\n'.join(lines))
    plot(rows, directory)
    return rows


def plot(rows, directory):
    import matplotlib.pyplot as plt
    modes = ('current_state_cv', 'delayed_state_cv', 'shared_ctrv', 'perfect_lookahead')
    labels = ['Current CV', 'Delayed CV', 'Shared CTRV', 'Oracle']
    fields = [('box_out_pct', 'Car box outside FOV [%]'), ('standoff_rmse_m', 'Standoff RMSE [m]'),
              ('distance_violation_pct', 'Distance below 4 m [%]')]
    fig, axes = plt.subplots(2, 3, figsize=(12, 7), layout='constrained')
    for r, route in enumerate(('team_route', 'smooth_lane_change')):
        for col, (metric, ylabel) in enumerate(fields):
            ax = axes[r, col]
            for j, controller in enumerate(('camera_tracking', 'camera_tracking_box')):
                values = [next(x for x in rows if x['route'] == route and x['information'] == mode and x['controller'] == controller) for mode in modes]
                bars = ax.bar(np.arange(4)+(j-.5)*.36, [v[metric] for v in values], .36,
                              label='Point constraint' if j == 0 else 'Eight-corner constraint', color=('#637a91', '#cf8347')[j])
                for bar, value in zip(bars, values):
                    if not value['completed']: bar.set_hatch('//')
            ax.set(xticks=np.arange(4), xticklabels=labels, ylabel=ylabel,
                   title=route.replace('_', ' '))
            maximum = max(x[metric] for x in rows if x['route'] == route)
            ax.set_ylim(0, max(1., maximum*1.13))
            if maximum == 0:
                ax.text(.5, .5, 'No sampled violations', transform=ax.transAxes,
                        ha='center', color='#555555')
            ax.tick_params(axis='x', labelsize=8); ax.grid(axis='y', alpha=.2); ax.set_axisbelow(True)
    axes[0, 0].legend(fontsize=8, loc='upper left')
    fig.suptitle('Whole-car framing versus following error\nMuJoCo simulation · same objective and dynamics · one packet-loss seed')
    fig.savefig(directory/'comparison.png', dpi=180)
    fig.savefig(directory/'comparison.pdf')
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    rows = summarize(args.directory)
    print(f'Saved {len(rows)} trial summaries and comparison figure in {args.directory}')
