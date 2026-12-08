"""Build paper/website figures and JSON from explicitly archived experiments."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR', str(ROOT/'.cache/matplotlib'))
os.environ['MPLBACKEND'] = 'Agg'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    parser.add_argument('--output', type=Path, default=ROOT/'docs/assets')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    results, reports, manifests = [], [], []
    for folder in args.runs:
        report = json.loads((folder/'summary.json').read_text()); reports.append(report)
        route = report['config'].get('scenario', 'team_route')
        for row in report['results']:
            results.append(dict(row, route=route, route_label='Team maneuver route' if route == 'team_route' else 'Smooth lane change'))
        manifests.append({'route': route, 'source_revision': report['git_commit'], 'working_tree_dirty': report['working_tree_dirty'],
                          'run_path': str(folder.relative_to(ROOT) if folder.is_absolute() else folder),
                          'source_sha256': report['source_sha256']})
    paper = args.output/'paper.pdf'
    data = {'schema_version': 1, 'updated_at': datetime.now(timezone.utc).isoformat(),
            'revision': reports[0]['git_commit'], 'paper_url': 'assets/paper.pdf' if paper.exists() else None,
            'video_url': None, 'results': results, 'manifests': manifests,
            'communication_evaluations': [{'route': report['config'].get('scenario', 'team_route'), 'results': report['communication_evaluation']} for report in reports],
            'timeline': [
                {'date': '2026-12-08', 'title': 'Reproducible team baseline', 'detail': 'Preserved the team notebook formulation; added checked solves and archived current-state/oracle comparisons.'},
                {'date': '2026-12-08', 'title': 'Communication and rigid-body study', 'detail': 'Added delayed/lossy state sharing, finite causal predictions, and thrust/torque-driven MuJoCo dynamics.'},
                {'date': '2026-12-08', 'title': 'Attitude-aware controller and ablation', 'detail': 'Compared a literature-informed tilt-lag model with a yaw-only ablation on two routes; retained partial failures and framing/distance tradeoffs.'}
            ]}
    (args.output/'project-results.json').write_text(json.dumps(data, indent=2, allow_nan=False)+'\n')

    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(9.8, 3.8), layout='constrained')
    labels, points, distances = [], [], []
    for route in ('team_route', 'smooth_lane_change'):
        subset = [r for r in results if r['route'] == route and r['plant'] == 'mujoco_rigid_body' and r['information_mode'] == 'current_state_cv' and r['controller'] != 'team_baseline']
        subset.sort(key=lambda r: r['controller'] != 'camera_tracking_no_attitude')
        for row in subset:
            if not row['completed']: continue
            labels.append(('Team route' if route == 'team_route' else 'Held-out route')+'\n'+('Yaw-only' if row['controller'] == 'camera_tracking_no_attitude' else 'Attitude-aware'))
            points.append(100*row['out_of_physical_fov_fraction']); distances.append(row['standoff_rmse_m'])
    colors = ['#b96535' if 'Yaw-only' in label else '#326e94' for label in labels]
    x = np.arange(len(labels))
    for ax, values, title, unit in zip(axes, [points, distances], ['Target point outside the camera', 'Distance from the 8 m reference'], ['Sample fraction [%]', 'Standoff RMSE [m]']):
        bars = ax.bar(x, values, color=colors, width=.65)
        ax.set_xticks(x, labels, fontsize=8); ax.set(title=title, ylabel=unit)
        ax.spines[['top', 'right']].set_visible(False); ax.grid(axis='y', alpha=.2); ax.set_axisbelow(True)
        ax.set_ylim(0, max(values+[.1])*1.25)
        ax.bar_label(bars, labels=[f'{v:.1f}' if unit.startswith('Sample') else f'{v:.2f}' for v in values], padding=4, fontsize=9)
    fig.suptitle('Same cost and limits, different prediction model · ideal current-state sharing', fontsize=11)
    fig.savefig(args.output/'controller-comparison.png', dpi=200)
    fig.savefig(args.output/'controller-comparison.pdf'); plt.close(fig)
    print(f'Built site/paper assets from {len(results)} recorded trials: {args.output}')


if __name__ == '__main__':
    main()
