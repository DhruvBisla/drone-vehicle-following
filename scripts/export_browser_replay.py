"""Export an archived MuJoCo trajectory for a static browser replay.

No controller, physics integration, or native renderer is run. Float arrays are
serialized without rounding; image coordinates are normalized optical X/Z,Y/Z.
Run from the repository root with .venv/bin/python scripts/export_browser_replay.py.
"""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_RUN = ROOT / ('results/tracking-20261208/team_route/'
                      'camera_tracking--mujoco_rigid_body--current_state_cv.npz')


def export(run, summary_path, output):
    summary = json.loads(summary_path.read_text())
    config = summary['config']
    controller, plant, information_mode = run.stem.split('--')
    record = next(row for row in summary['results']
                  if (row['controller'], row['plant'], row['information_mode'])
                  == (controller, plant, information_mode))
    if plant != 'mujoco_rigid_body':
        raise ValueError('The browser replay export expects a MuJoCo rigid-body run')
    dt = float(config['dt'])
    if not np.isfinite(dt) or dt <= 0:
        raise ValueError('Recorded sample interval must be finite and positive')
    count, horizon = int(record['executed_steps']) + 1, int(config['horizon']) + 1
    shapes = {
        'drone': (count, 7), 'car': (count, 7),
        'quaternion_wxyz': (count, 4), 'image_uv': (count, 2),
        'optical_depth': (count,), 'car_corner_uv': (count, 8, 2),
        'car_corner_depth': (count, 8),
        'car_predictions': (count - 1, horizon, 7),
    }
    with np.load(run, allow_pickle=False) as archive:
        arrays = {key: archive[key].copy() for key in shapes}
        prediction = archive['drone_predictions'].copy()
    for key, shape in shapes.items():
        if arrays[key].shape != shape or not np.all(np.isfinite(arrays[key])):
            raise ValueError(f'{key}: expected finite array of shape {shape}')
    if (prediction.ndim != 3 or prediction.shape[0] != count - 1
            or prediction.shape[1] not in (7, 9) or prediction.shape[2] != horizon
            or not np.all(np.isfinite(prediction))):
        raise ValueError('Unexpected or nonfinite drone prediction array')
    if not np.allclose(np.linalg.norm(arrays['quaternion_wxyz'], axis=1),
                       1., rtol=0, atol=1e-6):
        raise ValueError('Recorded quaternions must be normalized')
    if not np.isclose((count - 1) * dt, record['evaluated_duration_s'],
                      rtol=0, atol=1e-10):
        raise ValueError('Recorded sample count and duration disagree')
    camera = config['mpc']
    limits = np.tan(np.deg2rad([camera['fov_h_deg'], camera['fov_v_deg']]) / 2)
    standoff = np.linalg.norm(arrays['drone'][:, :3] - arrays['car'][:, :3], axis=1)
    # Match the archived evaluator's strictly-forward depth threshold exactly.
    point_visible = ((arrays['optical_depth'] > 1e-6)
                     & np.all(np.abs(arrays['image_uv']) <= limits, axis=1))
    corner_visible = ((arrays['car_corner_depth'] > 1e-6)
                      & np.all(np.abs(arrays['car_corner_uv']) <= limits, axis=2))
    box_visible = np.all(corner_visible, axis=1)
    checks = {
        'standoff_rmse_m': float(np.sqrt(np.mean((standoff - camera['d_ref']) ** 2))),
        'minimum_distance_m': float(standoff.min()),
        'out_of_physical_fov_fraction': float(np.mean(~point_visible)),
        'car_box_out_of_physical_fov_fraction': float(np.mean(~box_visible)),
    }
    for key, value in checks.items():
        if not np.isclose(value, record[key], rtol=0, atol=1e-12):
            raise ValueError(f'{key} disagrees with archived summary')
    try:
        source_run = run.resolve().relative_to(ROOT).as_posix()
    except ValueError:
        source_run = run.name
    data = {
        'schema_version': 1, 'kind': 'recorded-pose replay',
        'source': {
            'run': source_run, 'sha256': hashlib.sha256(run.read_bytes()).hexdigest(),
            'controller': controller, 'information_mode': information_mode,
            'plant': plant, 'revision': summary['git_commit'],
            'route': config['scenario'],
            'completed': record['completed'],
        },
        'dt': dt,
        'camera': {'tilt_deg': camera['cam_tilt_deg'],
                   'fov_h_deg': camera['fov_h_deg'], 'fov_v_deg': camera['fov_v_deg']},
        'vehicle': {'length_m': 4., 'width_m': 1.8, 'height_m': 1.5},
        'time_s': (np.arange(count) * dt).tolist(),
        **{key: value.tolist() for key, value in arrays.items()
           if key != 'car_predictions'},
        'drone_predictions': np.transpose(prediction[:, :3, :], (0, 2, 1)).tolist(),
        'car_predictions': arrays['car_predictions'][:, :, :3].tolist(),
        'metrics': {'standoff_m': standoff.tolist(),
                    'point_visible': point_visible.tolist(), 'box_visible': box_visible.tolist()},
        'reference': {'standoff_m': camera['d_ref'], 'minimum_separation_m': camera['d_min']},
        'conventions': {'world': 'right-handed, +z up; metres and seconds',
                        'body': '+x forward, +y left, +z up',
                        'quaternion': 'w,x,y,z; body-to-world rotation',
                        'image_uv': 'normalized optical X/Z,Y/Z; +x right, +y down',
                        'visibility': 'depth > 1e-6 m and physical FOV; no occlusion test'},
        'scope': 'Recorded trajectory visualization only; no new physics or controller execution.',
    }
    text = json.dumps(data, separators=(',', ':'), allow_nan=False) + '\n'
    # Verify JSON's decimal representation preserves every exported archive float.
    decoded = json.loads(text)
    for key, value in arrays.items():
        expected = value[:, :, :3] if key == 'car_predictions' else value
        if not np.array_equal(np.asarray(decoded[key]), expected):
            raise ValueError(f'{key}: float round trip changed archived values')
    if not np.array_equal(np.asarray(decoded['drone_predictions']),
                          np.transpose(prediction[:, :3, :], (0, 2, 1))):
        raise ValueError('Drone prediction float round trip failed')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(text)
    print(json.dumps({'output': str(output), 'samples': count,
                      'prediction_frames': count - 1, 'horizon_samples': horizon,
                      'duration_s': (count - 1) * dt, 'source_sha256': data['source']['sha256'],
                      'validation': 'shapes, finite values, quaternions, timing, metrics and float round trip passed',
                      'metrics': checks, 'bytes': output.stat().st_size}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, default=DEFAULT_RUN)
    parser.add_argument('--summary', type=Path, help='Defaults to summary.json beside the run')
    parser.add_argument('--output', type=Path, default=ROOT / 'docs/assets/replay-data.json')
    args = parser.parse_args()
    export(args.run, args.summary or args.run.parent / 'summary.json', args.output)


if __name__ == '__main__':
    main()
