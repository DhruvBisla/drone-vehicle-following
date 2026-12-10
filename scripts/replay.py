"""Replay recorded actual poses with MuJoCo (macOS: use mjpython)."""
import argparse
from pathlib import Path
import time

import mujoco
import numpy as np

from drone_following.mujoco_plant import MuJoCoPlant
from drone_following.parameters import load_config
from drone_following.state import DroneState


def load_replay(path):
    cfg = load_config(path/'config.json')
    with np.load(path/'trajectory.npz', allow_pickle=False) as archive:
        data = {key: archive[key] for key in ('time', 'drone', 'car', 'quaternion')}
    count = len(data['time'])
    for key, shape in [('time', (count,)), ('drone', (count, 13)), ('car', (count, 7)), ('quaternion', (count, 4))]:
        if count < 1 or data[key].shape != shape or not np.isfinite(data[key]).all():
            raise ValueError(f'Invalid recording array: {key}')
    if not np.allclose(np.diff(data['time']), cfg['dt'], rtol=0, atol=1e-8):
        raise ValueError('Recorded timestamps disagree with sample interval')
    if not np.allclose(np.linalg.norm(data['quaternion'], axis=1), 1., rtol=0, atol=1e-6):
        raise ValueError('Recorded quaternions must be unit length')
    x = data['drone'][0]
    plant = MuJoCoPlant(DroneState(x[:3], x[3:6], x[6]), cfg['dt'], cfg['camera']['tilt_deg'])
    plant.model.cam_fovy[plant.model.camera('drone_camera').id] = cfg['camera']['fov_v_deg']
    return cfg, data, plant


def assign_pose(plant, data, index):
    """Pose assignment is only for playback; no physics step is performed."""
    qp = plant.model.jnt_qposadr[plant.model.joint('drone_free').id]
    plant.data.qpos[qp:qp+3] = data['drone'][index, :3]
    plant.data.qpos[qp+3:qp+7] = data['quaternion'][index]
    car_id = plant.model.body_mocapid[plant.model.body('car').id]
    plant.data.mocap_pos[car_id] = data['car'][index, :3]
    yaw = data['car'][index, 6]
    plant.data.mocap_quat[car_id] = [np.cos(yaw/2), 0., 0., np.sin(yaw/2)]
    plant.data.time = data['time'][index]
    mujoco.mj_forward(plant.model, plant.data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--camera', choices=['follow', 'drone'], default='follow')
    parser.add_argument('--speed', type=float, default=1.)
    parser.add_argument('--duration', type=float, help='Maximum playback wall time in seconds')
    parser.add_argument('--validate-only', action='store_true')
    args = parser.parse_args()
    if not np.isfinite(args.speed) or args.speed <= 0:
        parser.error('Speed must be finite and positive')
    if args.duration is not None and (not np.isfinite(args.duration) or args.duration <= 0):
        parser.error('Duration must be finite and positive')
    cfg, data, plant = load_replay(args.run)
    drone_id = plant.model.body('drone').id
    for index in range(len(data['time'])):
        assign_pose(plant, data, index)
        if not np.allclose(plant.data.xpos[drone_id], data['drone'][index, :3], rtol=0, atol=1e-10):
            raise ValueError('Replay position transform mismatch')
        if not np.isclose(abs(plant.data.xquat[drone_id] @ data['quaternion'][index]), 1., rtol=0, atol=1e-6):
            raise ValueError('Replay orientation transform mismatch')
    print(f'Validated {len(data["time"])} recorded poses', flush=True)
    if args.validate_only:
        return
    from mujoco import viewer
    assign_pose(plant, data, 0)
    # A calibrated inset has the declared FOV aspect, independent of the native
    # viewport shape. Its image is for playback, never visibility statistics.
    height = 360
    width = round(height*np.tan(np.deg2rad(cfg['camera']['fov_h_deg']/2)) /
                  np.tan(np.deg2rad(cfg['camera']['fov_v_deg']/2)))
    with mujoco.Renderer(plant.model, height=height, width=width) as renderer:
        with viewer.launch_passive(plant.model, plant.data) as window:
            if args.camera == 'drone':
                window.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
                window.cam.fixedcamid = plant.model.camera('drone_camera').id
            else:
                window.cam.distance, window.cam.azimuth, window.cam.elevation = 22., -120., -25.
            started = time.monotonic()
            duration = max(cfg['dt'], data['time'][-1]-data['time'][0])/args.speed+1/30
            if args.duration is not None:
                duration = min(duration, args.duration)
            while window.is_running() and time.monotonic()-started < duration:
                before = time.monotonic()
                elapsed = max(0., before-started)*args.speed
                index = min(np.searchsorted(data['time']-data['time'][0], elapsed, side='right')-1, len(data['time'])-1)
                with window.lock():
                    assign_pose(plant, data, index)
                    if args.camera == 'follow':
                        window.cam.lookat[:] = .5*(data['drone'][index, :3]+data['car'][index, :3])
                    renderer.update_scene(plant.data, camera='drone_camera')
                    frame = renderer.render().copy()
                window.set_images((mujoco.MjrRect(0, 0, width, height), frame))
                window.sync()
                time.sleep(max(0., 1/30-(time.monotonic()-before)))


if __name__ == '__main__':
    main()
