"""Plot full coverage separately from matched-duration framing quality."""
import argparse
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR', str(ROOT / '.cache/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path)
    args = parser.parse_args()
    comparison = json.loads((args.archive / 'comparison.json').read_text())
    rows = comparison['rows']
    assert len(rows) == 18
    modes = {'current_state_cv': 'Current CV', 'delayed_state_cv': 'Delayed CV',
             'perfect_lookahead': 'Oracle'}
    controllers = {'framing_region': 'Region', 'framing_fixed': 'Fixed',
                   'framing_region_area': 'Region + area'}
    labels = [f"{controllers[r['controller']]} / {modes[r['information']]}" for r in rows]
    colors = ['#777777', '#176eae']
    fig, axes = plt.subplots(1, 2, figsize=(11, 8), sharey=True,
                             gridspec_kw={'width_ratios': [1.2, 1]})
    y = np.arange(len(rows))
    for i, (label, color) in enumerate(zip(['Hard predictor', 'Smoothed predictor'], colors)):
        steps = [r['baseline_steps' if i == 0 else 'candidate_steps'] for r in rows]
        axes[0].barh(y + (i-.5)*.30, np.array(steps)*.1, height=.27,
                     color=color, alpha=.85, label=label)
        fov = [r['common_quality'][i]['box_out_pct'] for r in rows]
        axes[1].scatter(fov, y+(i-.5)*.12, s=28, color=color, label=label, zorder=3)
    for index, row in enumerate(rows):
        values = [x['box_out_pct'] for x in row['common_quality']]
        axes[1].plot(values, [index-.06, index+.06], color='#bbbbbb', linewidth=1)
    axes[0].set_yticks(y, labels)
    axes[0].invert_yaxis()
    axes[0].set(xlim=(0, 19), xlabel='Executed duration [s]', title='Coverage of each 18 s run')
    axes[0].axvline(18, color='#444444', linestyle=':', linewidth=1)
    handles, legend_labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, legend_labels, loc='upper center', bbox_to_anchor=(.5, .95),
               ncol=2, frameon=False, fontsize=10)
    axes[1].set(xlabel='Whole car outside FOV [% of samples]',
                title='Quality on each pair\'s common prefix')
    for ax in axes:
        ax.axhline(8.5, color='#444444', linewidth=.8)
        ax.grid(axis='x', alpha=.2)
        ax.set_axisbelow(True)
        ax.spines[['top', 'right']].set_visible(False)
    fig.suptitle('Bounded torque approximation in the 13-state predictor', fontsize=15)
    fig.text(.02, .015,
             'Rows 1–9: team route; rows 10–18: smooth lane change. Both plants retain hard torque clipping.\n'
             'Same costs, bounds, communication and solver. Oracle uses future truth. Offline development routes; one packet-loss seed.',
             fontsize=9)
    fig.tight_layout(rect=(0, .06, 1, .91))
    for suffix in ['png', 'pdf']:
        fig.savefig(args.archive / f'comparison.{suffix}', dpi=170)
    plt.close(fig)


if __name__ == '__main__':
    main()
