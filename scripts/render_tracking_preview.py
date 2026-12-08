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
    fig = plt.figure(figsize=(11, 5.1))
    ax = fig.add_subplot(121, projection='3d'); camera = fig.add_subplot(122)
    fig.subplots_adjust(left=.025, right=.97, bottom=.16, top=.83, wspace=.30)
    fig.suptitle('Drone following with a rigid camera', fontsize=16, y=.96)
    fig.text(.5, .055, 'Recorded simulation states and geometric projection; no occlusion or image detector.', ha='center', fontsize=9, color='#555555')

    def draw(frame):
        k = indices[frame]; ax.clear(); camera.clear()
        c, s = np.cos(car[k, 6]), np.sin(car[k, 6])
        rotation_car = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        corners = corners_body @ rotation_car.T+car[k, :3]
        for i, j in edges: ax.plot(*corners[[i, j]].T, color='#b95f31', lw=1.5)
        trail = x[max(0, k-20):k+1, :3].copy()
        outside = (trail[:, 0] < car[k, 0]-12) | (trail[:, 0] > car[k, 0]+6) | (np.abs(trail[:, 1]-car[k, 1]) > 9)
        trail[outside] = np.nan
        ax.plot(*trail.T, color='#326d92', lw=1.8)
        road = car[max(0, k-20):min(len(car), k+20), :3].copy()
        outside = (road[:, 0] < car[k, 0]-12) | (road[:, 0] > car[k, 0]+6) | (np.abs(road[:, 1]-car[k, 1]) > 9)
        road[outside] = np.nan
        ax.plot(*road.T, color='#888888', ls='--', lw=1)
        rotation = np.empty(9); mujoco.mju_quat2Mat(rotation, arrays['quaternion_wxyz'][k]); rotation = rotation.reshape(3, 3)
        for direction in ([.7, .7, 0], [.7, -.7, 0]):
            arm = np.array([-np.array(direction), direction]) @ rotation.T+x[k, :3]
            ax.plot(*arm.T, color='#20485e', lw=3)
        ax.scatter(*x[k, :3], s=22, color='#326d92')
        ax.text(*x[k, :3]+[0, 0, .7], 'Drone', fontsize=8, color='#20485e')
        ax.set(xlim=(car[k, 0]-12, car[k, 0]+6), ylim=(car[k, 1]-9, car[k, 1]+9), zlim=(0, 9),
               xlabel='World x [m]', ylabel='World y [m]', title=f"MuJoCo state replay · t = {k*cfg['dt']:.1f} s")
        ax.set_box_aspect([18, 18, 9]); ax.view_init(elev=23, azim=-62)
        ax.tick_params(labelsize=8); ax.xaxis.label.set_size(9); ax.yaxis.label.set_size(9)
        ax.text2D(.02, .65, 'z [m]', transform=ax.transAxes, fontsize=9)
        uv, depth = arrays['car_corner_uv'][k], arrays['car_corner_depth'][k]
        for i, j in edges:
            if depth[i] > 1e-6 and depth[j] > 1e-6: camera.plot(*uv[[i, j]].T, color='#b95f31', lw=2)
        camera.axhline(0, color='#999999', ls=':', lw=.8); camera.axvline(0, color='#999999', ls=':', lw=.8)
        point = arrays['image_uv'][k]
        if np.all(np.isfinite(point)): camera.scatter(*point, color='#326d92', s=30, label='Car ground-reference point')
        inside = np.all(np.isfinite(point)) and np.all(np.abs(point) <= [tan_h, tan_v])
        camera.set(xlim=(-tan_h, tan_h), ylim=(tan_v, -tan_v), xlabel='Optical X/Z', ylabel='Optical Y/Z',
                   title='Rigid-camera view · '+('point in frame' if inside else 'point outside'))
        camera.set_aspect('equal'); camera.grid(alpha=.2)
        camera.tick_params(labelsize=9); camera.xaxis.label.set_size(10); camera.yaxis.label.set_size(10)
        return []

    animation = FuncAnimation(fig, draw, frames=len(indices), interval=1000/args.fps, blit=False)
    animation.save(output, writer=PillowWriter(fps=args.fps), dpi=100)
    draw(len(indices)//2); fig.savefig(output.with_suffix('.png'), dpi=150)
    plt.close(fig)
    print(f'Saved geometric replay: {output}; {len(indices)} frames, {len(x)} recorded samples')


if __name__ == '__main__':
    main()
