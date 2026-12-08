"""Verify setup components; this is not a drone-following experiment."""
import argparse
import importlib.metadata
import json
from pathlib import Path
import sys

import casadi as ca
import mujoco
import numpy as np
from drone_following.camera import Camera
from drone_following.state import CarState, DroneState
from drone_following.v2v import transmit_current_state, predict_constant_velocity

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless', action='store_true', help='Run without a viewer (the default).')
    parser.add_argument('--render', action='store_true', help='Also render camera images; needs macOS graphics access.')
    args = parser.parse_args()
    out = ROOT / 'outputs'
    out.mkdir(exist_ok=True)
    cfg = json.loads((ROOT / 'configs/baseline.json').read_text())
    car = CarState(0., [0, 0, 0], [4, 0, 0], 0.)
    packet = transmit_current_state(car)
    pred = predict_constant_velocity(packet, cfg['prediction_horizon_steps'], cfg['sample_time_s'])
    np.testing.assert_allclose(pred[-1].position, [8, 0, 0])
    drone = DroneState([-10, 0, 10], [0, 0, 0], 0.)
    cam = Camera(**cfg['camera'])
    pixel, depth, visible = cam.project(car.position, drone)
    assert visible and depth > 0
    opti = ca.Opti()
    x = opti.variable()
    opti.minimize((x - 2)**2)
    opti.subject_to(x >= 0)
    opti.solver('ipopt', {'print_time': False}, {'print_level': 0})
    sol = opti.solve()
    assert opti.stats()['success'] and abs(float(sol.value(x)) - 2) < 1e-5
    model = mujoco.MjModel.from_xml_path(str(ROOT / 'models/drone_car.xml'))
    data = mujoco.MjData(model)
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'drone')
    mujoco.mj_forward(model, data)
    initial = data.xpos[body].copy()
    mass = model.body_mass[body]
    for _ in range(250):
        data.xfrc_applied[body, :3] = mass * (np.array([.5, 0, 0]) - model.opt.gravity)
        mujoco.mj_step(model, data)
    mujoco.mj_forward(model, data)
    np.testing.assert_allclose(data.qvel[:3], [.25, 0, 0], atol=1e-8)
    np.testing.assert_allclose(data.xpos[body] - initial, [.0625, 0, 0], atol=.001)
    camera_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, 'drone_camera')
    origin, analytic_rotation = cam.pose(DroneState(data.xpos[body], data.qvel[:3], 0.))
    optical_rotation = data.cam_xmat[camera_id].reshape(3, 3) @ np.diag([1, -1, -1])
    np.testing.assert_allclose(origin, data.cam_xpos[camera_id], atol=1e-9)
    np.testing.assert_allclose(analytic_rotation, optical_rotation, atol=1e-9)
    report = {
        'kind': 'setup_verification_not_tracking_results',
        'python': sys.version.split()[0],
        'packages': {p: importlib.metadata.version(p) for p in ['numpy','mujoco','casadi','matplotlib','pytest','ipykernel']},
        'v2v_prediction': 'passed', 'camera_projection': 'passed',
        'camera_pixel': pixel.tolist(), 'camera_depth_m': depth,
        'solver': opti.stats()['return_status'], 'solver_test': 'scalar quadratic only',
        'physics': '250 force-driven integration steps passed; not a quadrotor controller',
        'camera_pose_matches_mujoco': True,
        'rendering': 'not requested',
    }
    if args.render:
        from PIL import Image
        with mujoco.Renderer(model, height=cam.height, width=cam.width) as renderer:
            for name, filename in [('drone_camera', 'smoke_camera.png'), ('overview', 'smoke_overview.png')]:
                renderer.update_scene(data, camera=name)
                frame = renderer.render()
                assert np.ptp(frame) > 0
                Image.fromarray(frame).save(out / filename)
        report['rendering'] = 'passed: smoke_camera.png and smoke_overview.png'
    report_path = out / ('smoke_render.json' if args.render else 'smoke_test.json')
    report_path.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
