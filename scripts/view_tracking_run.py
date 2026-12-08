"""Replay recorded poses in MuJoCo; no controller or new physics is executed.

macOS: .venv/bin/mjpython scripts/view_tracking_run.py path/to/run.npz
Data-only validation: .venv/bin/python scripts/view_tracking_run.py run.npz --validate-only
Recorded positions and quaternions are assigned deliberately for visualization.
This replay is not a new simulation, rendering validation, or hardware evidence.
The default decorated scene is shared with the browser; --plain uses base geometry.
"""

import argparse
import json
from pathlib import Path
import time

import mujoco
import numpy as np

if __package__:
    from .replay_scene import ReplayScene, verify_physical_fields, verify_pose_equivalence
else:
    from replay_scene import ReplayScene, verify_physical_fields, verify_pose_equivalence


def read_run(path, summary_path, dt_override, tilt_override):
    """Validate data and timing without opening an OpenGL context."""
    with np.load(path, allow_pickle=False) as archive:
        needed = ['drone', 'car', 'quaternion_wxyz']
        missing = [key for key in needed if key not in archive]
        if missing:
            raise ValueError(f'Run is missing recorded arrays: {missing}')
        arrays = {key: np.asarray(archive[key], dtype=float).copy() for key in needed}
    count = len(arrays['drone'])
    if count < 1 or arrays['drone'].shape != (count, 7) or arrays['car'].shape != (count, 7):
        raise ValueError('drone and car must have matching nonempty shape (samples,7)')
    if arrays['quaternion_wxyz'].shape != (count, 4):
        raise ValueError('quaternion_wxyz must have shape (samples,4)')
    if not all(np.all(np.isfinite(value)) for value in arrays.values()):
        raise ValueError('Replay state arrays must be finite')
    norms = np.linalg.norm(arrays['quaternion_wxyz'], axis=1)
    if not np.allclose(norms, 1., rtol=0, atol=1e-6):
        raise ValueError('Recorded quaternions must already be unit length within 1e-6')
    if not np.allclose(arrays['car'][:, 2], 0., rtol=0, atol=1e-8):
        raise ValueError('Replay scene expects a ground-plane car reference at z=0')
    metadata = json.loads(summary_path.read_text()) if summary_path.is_file() else {}
    config = metadata.get('config', {})
    dt = dt_override if dt_override is not None else config.get('dt')
    tilt = tilt_override if tilt_override is not None else config.get('mpc', {}).get('cam_tilt_deg')
    if dt is None:
        raise ValueError('No recorded dt found. Supply --dt or a sibling summary.json containing config.dt')
    if tilt is None:
        raise ValueError('No recorded camera tilt found. Supply --camera-tilt or summary config.mpc.cam_tilt_deg')
    if not np.isfinite(dt) or dt <= 0 or not np.isfinite(tilt) or not 0 <= tilt < 90:
        raise ValueError('Require finite dt>0 and camera tilt in [0,90)')
    return arrays, float(dt), float(tilt)


def assign_recorded_pose(scene, arrays, index):
    """Visualization-only pose assignment. This function never calls mj_step."""
    scene.assign_pose(arrays, index)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='NPZ produced by run_tracking_experiment.py')
    parser.add_argument('--summary', type=Path, help='Defaults to summary.json beside the NPZ')
    parser.add_argument('--dt', type=float, help='Explicit sample-time override when metadata is unavailable')
    parser.add_argument('--camera-tilt', type=float, help='Explicit camera mounting angle override in degrees')
    parser.add_argument('--camera', choices=['follow', 'drone', 'overview'], default='follow')
    parser.add_argument('--fps', type=float, default=30., help='Maximum display update rate; samples are held, not interpolated')
    parser.add_argument('--speed', type=float, default=1., help='Playback speed relative to recorded simulation time')
    parser.add_argument('--duration', type=float, help='Optional maximum wall-clock playback duration in seconds')
    parser.add_argument('--validate-only', action='store_true', help='Check arrays and replay transforms without graphics')
    parser.add_argument('--plain', action='store_true', help='Use the original model geometry without presentation decorations')
    args = parser.parse_args()
    if any(not np.isfinite(value) or value <= 0 for value in [args.fps, args.speed]):
        parser.error('fps and speed must be finite and positive')
    if args.duration is not None and (not np.isfinite(args.duration) or args.duration <= 0):
        parser.error('duration must be finite and positive')
    try:
        arrays, dt, tilt = read_run(args.run, args.summary or args.run.parent/'summary.json', args.dt, args.camera_tilt)
    except (ValueError, OSError, KeyError) as error:
        parser.error(str(error))
    scene = ReplayScene(arrays, dt, tilt, plain=args.plain)
    # Validate each sample's forward transform independently of GUI availability.
    for index in range(len(arrays['drone'])):
        assign_recorded_pose(scene, arrays, index)
        actual = scene.data.xpos[scene.model.body('drone').id]
        if not np.allclose(actual, arrays['drone'][index, :3], rtol=0, atol=1e-10):
            raise RuntimeError('Recorded pose assignment disagrees with MuJoCo body transform')
        orientation = scene.data.xquat[scene.model.body('drone').id]
        if not np.isclose(abs(orientation @ arrays['quaternion_wxyz'][index]), 1., rtol=0, atol=1e-6):
            raise RuntimeError('Recorded quaternion disagrees with MuJoCo body orientation')
    count = len(arrays['drone'])
    comparison = ReplayScene(arrays, dt, tilt, plain=not args.plain)
    plain, decorated = (scene, comparison) if args.plain else (comparison, scene)
    physical_error = verify_physical_fields(plain.model, decorated.model)
    pose_error = verify_pose_equivalence(plain, decorated, arrays)
    summary = {'kind': 'recorded-pose replay only; no new physics or controller execution',
               'run': str(args.run), 'samples': count, 'sample_dt_s': dt,
               'recorded_duration_s': (count-1)*dt, 'camera_tilt_deg': tilt,
               'scene': 'original geometry' if args.plain else 'shared decorated presentation scene',
               'physical_field_max_error': physical_error,
               'plain_vs_decorated_pose_and_camera_max_error': pose_error,
               'data_and_pose_validation': 'passed', 'graphics_validation': 'not attempted'}
    print(json.dumps(summary, indent=2), flush=True)
    if args.validate_only:
        return 0
    # Delayed import: --validate-only must not request a graphics context.
    from mujoco import viewer as native_viewer
    assign_recorded_pose(scene, arrays, 0)
    print('REPLAY VISUALIZATION ONLY. Recorded poses are assigned; no mj_step is called.', flush=True)
    with native_viewer.launch_passive(scene.model, scene.data) as viewer:
        if args.camera in ['drone', 'overview']:
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
            viewer.cam.fixedcamid = scene.model.camera('drone_camera' if args.camera == 'drone' else 'overview').id
        else:
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            viewer.cam.azimuth = -120
            viewer.cam.elevation = -25
            viewer.cam.distance = 18
        start = time.monotonic()
        # Keep the final recorded pose visible for one display frame.
        end = max(dt, (count-1)*dt)/args.speed + 1/args.fps
        if args.duration is not None:
            end = min(end, args.duration)
        while viewer.is_running():
            before = time.monotonic()
            elapsed = before-start
            if elapsed >= end:
                break
            index = min(int(elapsed*args.speed/dt), count-1)
            with viewer.lock():
                assign_recorded_pose(scene, arrays, index)
                if args.camera == 'follow':
                    viewer.cam.lookat[:] = .5*(arrays['drone'][index, :3]+arrays['car'][index, :3])
            viewer.sync()
            time.sleep(max(0., 1/args.fps-(time.monotonic()-before)))
    print('Replay closed. No new dynamics validation was performed.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
