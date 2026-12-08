"""Make a scientific animation from recorded states, not a MuJoCo GPU render.

The right panel reprojects the saved car-box corners in the actual camera frame.
It is a geometric wireframe without occlusion, textures, or image perception.
"""
import argparse
import json
import os
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR', str(ROOT/'.cache/matplotlib'))
os.environ['MPLBACKEND'] = 'Agg'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--fps', type=int, default=5)
    args = parser.parse_args()
    if args.fps < 1 or args.fps > 30: parser.error('fps must be between 1 and 30')
    output = args.output or args.run.with_suffix('.gif')
    if output.exists(): parser.error('Choose a new output path to preserve previous previews')
    cfg = json.loads((args.run.parent/'summary.json').read_text())['config']
    with np.load(args.run, allow_pickle=False) as saved:
        arrays = {k: saved[k].copy() for k in ('drone', 'car', 'quaternion_wxyz', 'car_corner_uv', 'car_corner_depth', 'image_uv')}
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    x, car = arrays['drone'], arrays['car']
    indices = np.unique(np.r_[np.arange(0, len(x), max(1, round(1/(args.fps*cfg['dt'])))), len(x)-1])
    edges = [(i, j) for i in range(8) for j in range(i+1, 8) if (i ^ j) in (1, 2, 4)]
    corners_body = np.array([[cx, cy, cz] for cx in (-2., 2.) for cy in (-.9, .9) for cz in (0., 1.5)])
    tan_h, tan_v = np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'], cfg['mpc']['fov_v_deg']])/2)
    fig = plt.figure(figsize=(10, 4.6), layout='constrained')
    ax = fig.add_subplot(121, projection='3d'); camera = fig.add_subplot(122)
    fig.suptitle('Recorded closed loop: drone motion and actual camera geometry', fontsize=12)

    def draw(frame):
        k = indices[frame]; ax.clear(); camera.clear()
        c, s = np.cos(car[k, 6]), np.sin(car[k, 6])
        rotation_car = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        corners = corners_body @ rotation_car.T+car[k, :3]
        for i, j in edges: ax.plot(*corners[[i, j]].T, color='#b95f31', lw=1.5)
        trail = x[max(0, k-35):k+1, :3]
        ax.plot(*trail.T, color='#326d92', lw=1.8)
        road = car[max(0, k-60):min(len(car), k+40), :3]
        ax.plot(*road.T, color='#888888', ls='--', lw=1)
        rotation = np.empty(9); mujoco.mju_quat2Mat(rotation, arrays['quaternion_wxyz'][k]); rotation = rotation.reshape(3, 3)
        for direction in ([.7, .7, 0], [.7, -.7, 0]):
            arm = np.array([-np.array(direction), direction]) @ rotation.T+x[k, :3]
            ax.plot(*arm.T, color='#20485e', lw=3)
        ax.scatter(*x[k, :3], s=22, color='#326d92')
        ax.text(*x[k, :3]+[0, 0, .7], 'Drone', fontsize=8, color='#20485e')
        ax.set(xlim=(car[k, 0]-12, car[k, 0]+6), ylim=(car[k, 1]-9, car[k, 1]+9), zlim=(0, 9),
               xlabel='World x [m]', ylabel='World y [m]', zlabel='z [m]', title=f"t = {k*cfg['dt']:.1f} s")
        ax.set_box_aspect([18, 18, 9]); ax.view_init(elev=23, azim=-62)
        uv, depth = arrays['car_corner_uv'][k], arrays['car_corner_depth'][k]
        for i, j in edges:
            if depth[i] > 1e-6 and depth[j] > 1e-6: camera.plot(*uv[[i, j]].T, color='#b95f31', lw=2)
        camera.axhline(0, color='#999999', ls=':', lw=.8); camera.axvline(0, color='#999999', ls=':', lw=.8)
        point = arrays['image_uv'][k]
        if np.all(np.isfinite(point)): camera.scatter(*point, color='#326d92', s=30, label='Car ground-reference point')
        inside = np.all(np.isfinite(point)) and np.all(np.abs(point) <= [tan_h, tan_v])
        camera.set(xlim=(-tan_h, tan_h), ylim=(tan_v, -tan_v), xlabel='Optical X/Z', ylabel='Optical Y/Z',
                   title='Actual body-mounted camera — '+('point in view' if inside else 'point outside'))
        camera.set_aspect('equal'); camera.grid(alpha=.2)
        camera.text(.02, .02, 'Geometric replay; no occlusion or camera-image detector', transform=camera.transAxes, fontsize=7, va='bottom')
        return []

    animation = FuncAnimation(fig, draw, frames=len(indices), interval=1000/args.fps, blit=False)
    animation.save(output, writer=PillowWriter(fps=args.fps), dpi=100)
    draw(len(indices)//2); fig.savefig(output.with_suffix('.png'), dpi=150)
    plt.close(fig)
    print(f'Saved geometric replay: {output}; {len(indices)} frames, {len(x)} recorded samples')


if __name__ == '__main__':
    main()
