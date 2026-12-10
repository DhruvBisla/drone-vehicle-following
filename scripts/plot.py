"""Plot actual following geometry, camera metrics, and applied commands."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from drone_following.geometry import reference_area
from drone_following.parameters import load_config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='Run directory containing trajectory.npz')
    args = parser.parse_args()
    cfg = load_config(args.run/'config.json')
    with np.load(args.run/'trajectory.npz', allow_pickle=False) as archive:
        data = {key: archive[key] for key in archive.files}
    t = data['time']
    fig, axes = plt.subplots(3, 2, figsize=(12, 10), constrained_layout=True)
    ax = axes[0, 0]
    ax.plot(data['car'][:, 0], data['car'][:, 1], label='Car')
    ax.plot(data['drone'][:, 0], data['drone'][:, 1], label='Drone')
    ax.set(xlabel='World x (m)', ylabel='World y (m)', title='Ground tracks', aspect='equal')
    ax.legend()
    ax = axes[0, 1]
    for j, (name, color) in enumerate(zip(('x', 'y', 'z'), ('C0', 'C1', 'C2'))):
        ax.plot(t, data['relative_position'][:, j], label=name, color=color)
        ax.axhspan(cfg['region']['preferred_min'][j], cfg['region']['preferred_max'][j], color=color, alpha=.08)
    ax.set(xlabel='Time (s)', ylabel='Car-frame position (m)', title='Preferred intervals shaded')
    ax.legend()
    ax = axes[1, 0]
    ax.plot(t, data['image_center'][:, 0], label='Horizontal')
    ax.plot(t, data['image_center'][:, 1], label='Vertical')
    ax.axhline(1, color='0.6', linestyle='--'); ax.axhline(-1, color='0.6', linestyle='--')
    ax.scatter(t[~data['whole_car_visible']], np.zeros(np.sum(~data['whole_car_visible'])), marker='x', color='red', label='Car outside FOV')
    ax.set(xlabel='Time (s)', ylabel='Fraction of half image', title='Image center')
    ax.legend()
    ax = axes[1, 1]
    ax.plot(t, data['image_area']/reference_area(cfg['camera']), label='Area / reference')
    ax.axhline(1, color='0.6', linestyle='--')
    invalid = ~data['projection_valid']
    ax.scatter(t[invalid], np.zeros(invalid.sum()), marker='x', color='red', label='Invalid projection')
    ax.set(xlabel='Time (s)', ylabel='Relative image area', title='Projected ellipsoid')
    ax.legend()
    ax = axes[2, 0]
    for prefix in ('preferred', 'outer'):
        ax.plot(t, np.linalg.norm(data[prefix+'_excursions'], axis=1), label=prefix.capitalize())
    ax.set(xlabel='Time (s)', ylabel='Distance outside box (m)', title='Actual region excursions')
    ax.legend()
    ax = axes[2, 1]
    for j, name in enumerate(('ax', 'ay', 'az', 'yaw-reference rate')):
        ax.step(t[:-1], data['inputs'][:, j], where='post', label=name)
    ax.set(xlabel='Time (s)', ylabel='m/s² or rad/s', title='Applied commands')
    ax.legend()
    for ax in axes.flat:
        ax.grid(alpha=.2)
    output = args.run/'trajectory.png'
    fig.savefig(output, dpi=150)
    plt.close(fig)
    print(output.resolve())


if __name__ == '__main__':
    main()
