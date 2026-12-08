"""Shared decorated scene for native and browser pose replay, never simulation.

The source dynamics model stays unchanged. Road, wheel, motor and rotor geoms
have zero mass and no contacts. Original compiled body inertia is copied into
the derived model explicitly, including the prescribed-motion car body.
"""

from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
BASE_MODEL = ROOT / 'models/tracking_quadrotor.xml'


def numbers(values):
    return ' '.join(format(float(value), '.17g') for value in np.atleast_1d(values))


def decorative_geom(parent, name, kind, size, position, rgba, quaternion=None):
    attributes = {'name': name, 'type': kind, 'size': numbers(size),
                  'pos': numbers(position), 'rgba': numbers(rgba),
                  'mass': '0', 'contype': '0', 'conaffinity': '0'}
    if quaternion is not None:
        attributes['quat'] = numbers(quaternion)
    return ET.SubElement(parent, 'geom', attributes)


def _add_road(world, car):
    first, last = car[0], car[-1]
    path = np.vstack((
        first[:2] - 18 * np.array([np.cos(first[6]), np.sin(first[6])]),
        car[:, :2],
        last[:2] + 18 * np.array([np.cos(last[6]), np.sin(last[6])]),
    ))
    # Omit repeated positions without creating zero-sized geoms.
    keep = np.r_[True, np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-9]
    path = path[keep]
    steps = np.diff(path, axis=0)
    lengths = np.linalg.norm(steps, axis=1)
    cumulative = np.r_[0., np.cumsum(lengths)]
    for index, (a, b, length) in enumerate(zip(path[:-1], path[1:], lengths)):
        angle = np.arctan2(b[1] - a[1], b[0] - a[0])
        decorative_geom(world, f'road_segment_{index:03d}', 'box',
                        [length / 2 + .025, 3., .002], [*(.5 * (a + b)), .003],
                        [.68, .72, .70, 1.], [np.cos(angle/2), 0, 0, np.sin(angle/2)])
    for index, distance in enumerate(np.arange(1., cumulative[-1] - .7, 4.)):
        segment = min(np.searchsorted(cumulative, distance, side='right') - 1, len(steps) - 1)
        fraction = (distance - cumulative[segment]) / lengths[segment]
        position = path[segment] + fraction * steps[segment]
        angle = np.arctan2(steps[segment, 1], steps[segment, 0])
        decorative_geom(world, f'road_dash_{index:03d}', 'box', [.7, .055, .001],
                        [*position, .007], [.96, .96, .91, 1.],
                        [np.cos(angle/2), 0, 0, np.sin(angle/2)])


def build_scene_xml(car, camera_tilt_deg=25., *, model_path=BASE_MODEL, plain=False):
    """Create deterministic presentation MJCF from a route and the base model."""
    car = np.asarray(car, dtype=float)
    if car.ndim != 2 or len(car) < 1 or car.shape[1] < 7 or not np.all(np.isfinite(car)):
        raise ValueError('Scene route must be a finite nonempty array of car states')
    if not np.isfinite(camera_tilt_deg) or not 0 <= camera_tilt_deg < 90:
        raise ValueError('Camera tilt must be finite and in [0,90) degrees')
    root = ET.fromstring(Path(model_path).read_text())
    tilt = np.deg2rad(camera_tilt_deg)
    root.find(".//camera[@name='drone_camera']").set(
        'xyaxes', numbers([0, -1, 0, np.sin(tilt), 0, np.cos(tilt)]))
    if not plain:
        root.set('model', 'decorated_recorded_pose_replay_only')
        root.insert(0, ET.Comment('Presentation scene only; no physics is stepped. '
                                  'Original dynamics model and experiment parameters are unchanged.'))
        base = mujoco.MjModel.from_xml_path(str(model_path))
        for name in ('car', 'drone'):
            body = root.find(f".//body[@name='{name}']")
            compiled = base.body(name)
            inertial = body.find('inertial')
            if inertial is None:
                inertial = ET.Element('inertial')
                body.insert(0, inertial)
            inertial.attrib.clear()
            inertial.attrib.update(pos=numbers(compiled.ipos), quat=numbers(compiled.iquat),
                                   mass=numbers(compiled.mass), diaginertia=numbers(compiled.inertia))
        car_body = root.find(".//body[@name='car']")
        chassis = car_body.find("geom[@name='car_body']")
        chassis.set('size', '2 0.82 0.4')
        chassis.set('pos', '0 0 0.65')
        for index, (x, y) in enumerate((x, y) for x in (-1.25, 1.25) for y in (-.82, .82)):
            decorative_geom(car_body, f'car_wheel_{index}', 'cylinder', [.3, .08],
                            [x, y, .3], [.21, .23, .24, 1.],
                            [np.sqrt(.5), np.sqrt(.5), 0, 0])
        drone = root.find(".//body[@name='drone']")
        for index, (x, y) in enumerate((x, y) for x in (-.35, .35) for y in (-.35, .35)):
            decorative_geom(drone, f'drone_motor_{index}', 'cylinder', [.045, .04],
                            [x, y, .02], [.26, .29, .30, 1.])
            decorative_geom(drone, f'drone_rotor_{index}', 'cylinder', [.145, .002],
                            [x, y, .07], [.34, .37, .40, .72])
        _add_road(root.find('worldbody'), car)
    ET.indent(root, space='  ')
    return ET.tostring(root, encoding='unicode') + '\n'


def verify_physical_fields(base, decorated):
    """Check common body/joint fields unaffected by presentation geometry."""
    fields = ('body_parentid', 'body_mocapid', 'body_pos', 'body_quat', 'body_mass',
              'body_inertia', 'body_ipos', 'body_iquat', 'body_jntnum',
              'jnt_type', 'jnt_bodyid', 'jnt_qposadr', 'jnt_dofadr', 'jnt_pos',
              'jnt_axis', 'jnt_stiffness', 'jnt_range', 'qpos0', 'dof_damping',
              'dof_armature', 'dof_frictionloss', 'cam_pos', 'cam_quat', 'cam_fovy')
    maximum = 0.
    for field in fields:
        a, b = np.asarray(getattr(base, field)), np.asarray(getattr(decorated, field))
        if a.shape != b.shape or not np.allclose(a, b, rtol=0, atol=1e-11):
            raise ValueError(f'Presentation scene changed physical/model field: {field}')
        if a.size:
            maximum = max(maximum, float(np.max(np.abs(a - b))))
    if not np.array_equal(base.opt.gravity, decorated.opt.gravity):
        raise ValueError('Presentation scene changed gravity')
    return maximum


class ReplayScene:
    """Lightweight model/data adapter that assigns poses and only calls mj_forward."""

    def __init__(self, arrays, control_dt, camera_tilt_deg, *, plain=False, model_path=BASE_MODEL):
        self.control_dt = float(control_dt)
        xml = build_scene_xml(arrays['car'], camera_tilt_deg, model_path=model_path, plain=plain)
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        joint = self.model.joint('drone_free').id
        self.qpos_address = int(self.model.jnt_qposadr[joint])
        self.qvel_address = int(self.model.jnt_dofadr[joint])
        self.car_mocap_id = int(self.model.body_mocapid[self.model.body('car').id])

    def assign_pose(self, arrays, index):
        row, car = arrays['drone'][index], arrays['car'][index]
        qp, qv = self.qpos_address, self.qvel_address
        self.data.qpos[qp:qp+3] = row[:3]
        self.data.qpos[qp+3:qp+7] = arrays['quaternion_wxyz'][index]
        self.data.qvel[qv:qv+3] = row[3:6]
        self.data.qvel[qv+3:qv+6] = 0.
        self.data.mocap_pos[self.car_mocap_id] = [car[0], car[1], 0.]
        self.data.mocap_quat[self.car_mocap_id] = [np.cos(car[6]/2), 0., 0., np.sin(car[6]/2)]
        self.data.time = index * self.control_dt
        mujoco.mj_forward(self.model, self.data)


def verify_pose_equivalence(plain, decorated, arrays):
    """Compare recorded body/camera transforms across both native scenes."""
    fields = ('xpos', 'xquat', 'xmat', 'xipos', 'ximat', 'cam_xpos', 'cam_xmat')
    maximum = 0.
    for index in range(len(arrays['drone'])):
        plain.assign_pose(arrays, index)
        decorated.assign_pose(arrays, index)
        for field in fields:
            a, b = getattr(plain.data, field), getattr(decorated.data, field)
            if not np.allclose(a, b, rtol=0, atol=1e-11):
                raise ValueError(f'Presentation scene changed {field} at sample {index}')
            maximum = max(maximum, float(np.max(np.abs(a - b))))
    return maximum
