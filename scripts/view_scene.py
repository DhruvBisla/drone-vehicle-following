"""Interactive setup scene, not an MPC demo. macOS: use .venv/bin/mjpython."""
import argparse
from pathlib import Path
import time
import mujoco
import mujoco.viewer
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=60., help='Viewer duration in seconds; close early with the window close button.')
    args = parser.parse_args()
    if not np.isfinite(args.duration) or args.duration <= 0:
        parser.error('duration must be positive and finite')
    root = Path(__file__).resolve().parents[1]
    model = mujoco.MjModel.from_xml_path(str(root / 'models/drone_car.xml'))
    data = mujoco.MjData(model)
    drone = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'drone')
    start = time.monotonic()
    steps = 0
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = [-3, 0, 4]
        viewer.cam.distance = 30
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -30
        while viewer.is_running() and time.monotonic() - start < args.duration:
            tick = time.monotonic()
            data.xfrc_applied[drone, :3] = -model.body_mass[drone] * model.opt.gravity
            mujoco.mj_step(model, data)
            viewer.sync()
            steps += 1
            time.sleep(max(0., model.opt.timestep - (time.monotonic() - tick)))
    print(f'Setup viewer exited normally after {steps} physics steps. No MPC controller was run.')


if __name__ == '__main__':
    main()
