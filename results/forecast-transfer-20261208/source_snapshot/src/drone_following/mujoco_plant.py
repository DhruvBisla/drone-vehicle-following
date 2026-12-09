"""Illustrative free-rigid-body plant with ideal collective thrust/body torques.

The outer controller commands net world acceleration and yaw rate. An inner
attitude loop must tilt the simulated body to produce horizontal acceleration;
the camera follows its actual roll, pitch and yaw. No drone states are assigned
after initialization. This is not a rotor-calibrated or hardware-validated model.

MuJoCo conventions verified against official documentation:
https://mujoco.readthedocs.io/en/stable/overview.html#floating-objects
Free-joint linear velocity is world-frame; angular velocity is body-local.
https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-applyft
We transform thrust/torque to world coordinates and apply them at the COM with
mj_applyFT, avoiding any ambiguity about generalized-force coordinates.
"""

from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .state import CarState, DroneState, vector3


def _vee(skew):
    return np.array([skew[2, 1], skew[0, 2], skew[1, 0]])


def _desired_rotation(force_world, yaw):
    """Align body +z with force and preserve commanded Euler yaw when upright.

    A projected-heading construction changes Euler yaw under simultaneous
    roll/pitch. The exact ZYX construction here matches the outer yaw input.
    """
    magnitude = np.linalg.norm(force_world)
    b3 = force_world / magnitude if magnitude > 1e-9 else np.array([0., 0., 1.])
    cy, sy = np.cos(yaw), np.sin(yaw)
    roll = np.arcsin(np.clip(sy*b3[0]-cy*b3[1], -1., 1.))
    pitch = np.arctan2(cy*b3[0]+sy*b3[1], b3[2])
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


class MuJoCoPlant:
    """A fixed-step rigid-body plant with an illustrative inner attitude loop.

    All units are SI, body axes are forward/left/up, world +z is up. Default
    attitude stiffness [2,2,1] N m and damping [.35,.35,.25] N m s correspond
    to small-angle natural frequencies about [10,10,5] rad/s and damping ratios
    about [.875,.875,.625] with the default inertia. These are chosen numerical
    design values, not identified vehicle properties. Torque limits add lag.

    The attitude loop includes gyroscopic compensation and reference yaw-rate
    feedforward. It does not differentiate discontinuous outer acceleration
    commands or include a separate position/velocity feedback loop.
    """

    def __init__(
        self, initial_state: DroneState, control_dt: float, camera_tilt_deg: float = 25.,
        *, physics_dt: float = .002, mass: float = 1.,
        inertia=(.02, .02, .04), max_thrust: float = 25.,
        max_torque=(.8, .8, .3), attitude_kp=(2., 2., 1.),
        attitude_kd=(.35, .35, .25),
    ):
        if not np.isfinite(control_dt) or control_dt <= 0:
            raise ValueError("control_dt must be finite and positive")
        if not np.isfinite(physics_dt) or not 0 < physics_dt <= .002:
            raise ValueError("physics_dt must be positive and no greater than 0.002 s")
        if not np.isfinite(mass) or mass <= 0 or not np.isfinite(max_thrust) or max_thrust <= 0:
            raise ValueError("mass and max_thrust must be finite and positive")
        if not np.isfinite(camera_tilt_deg) or not 0 <= camera_tilt_deg < 90:
            raise ValueError("camera_tilt_deg must be in [0,90)")
        self.inertia = vector3(inertia)
        self.max_torque = vector3(max_torque)
        self.attitude_kp = vector3(attitude_kp)
        self.attitude_kd = vector3(attitude_kd)
        if any(np.any(x <= 0) for x in [self.inertia, self.max_torque, self.attitude_kp, self.attitude_kd]):
            raise ValueError("inertia, torque limits and gains must be positive three-vectors")
        if np.max(self.inertia) > np.sum(self.inertia) - np.max(self.inertia) + 1e-12:
            raise ValueError("principal moments must satisfy the inertia triangle inequalities")
        self.control_dt = float(control_dt)
        self.substeps = int(np.ceil(control_dt / physics_dt))
        self.physics_dt = self.control_dt / self.substeps
        self.mass = float(mass)
        self.max_thrust = float(max_thrust)
        self.camera_tilt_deg = float(camera_tilt_deg)
        self._yaw_reference = float(initial_state.yaw)
        self._unwrapped_yaw = float(initial_state.yaw)
        xml_path = Path(__file__).resolve().parents[2] / 'models/tracking_quadrotor.xml'
        xml = ET.fromstring(xml_path.read_text())
        xml.find('option').set('timestep', str(self.physics_dt))
        inertial = xml.find(".//body[@name='drone']/inertial")
        inertial.set('mass', str(self.mass))
        inertial.set('diaginertia', ' '.join(map(str, self.inertia)))
        tilt = np.deg2rad(camera_tilt_deg)
        xml.find(".//camera[@name='drone_camera']").set(
            'xyaxes', f'0 -1 0 {np.sin(tilt)} 0 {np.cos(tilt)}')
        self.model = mujoco.MjModel.from_xml_string(ET.tostring(xml, encoding='unicode'))
        self.data = mujoco.MjData(self.model)
        self._body_id = self.model.body('drone').id
        self._camera_id = self.model.camera('drone_camera').id
        joint_id = self.model.joint('drone_free').id
        self._qpos_adr = int(self.model.jnt_qposadr[joint_id])
        self._qvel_adr = int(self.model.jnt_dofadr[joint_id])
        self._car_mocap_id = int(self.model.body_mocapid[self.model.body('car').id])
        qp, qv = self._qpos_adr, self._qvel_adr
        self.data.qpos[qp:qp+3] = initial_state.position
        self.data.qpos[qp+3:qp+7] = [np.cos(initial_state.yaw / 2), 0., 0., np.sin(initial_state.yaw / 2)]
        self.data.qvel[qv:qv+3] = initial_state.velocity
        self.data.qvel[qv+3:qv+6] = 0.
        mujoco.mj_forward(self.model, self.data)
        self._physics_steps = 0
        self._thrust_saturation_steps = 0
        self._torque_saturation_steps = 0
        self._torque_saturation_axis_steps = np.zeros(3, dtype=int)
        self._last_thrust = 0.
        self._last_requested_thrust = 0.
        self._last_torque = np.zeros(3)
        self._last_requested_torque = np.zeros(3)
        self._max_applied_thrust = 0.
        self._max_abs_applied_torque = np.zeros(3)

    def state(self) -> DroneState:
        """Return realized world position/velocity and unwrapped Euler yaw."""
        rotation = self.data.xmat[self._body_id].reshape(3, 3)
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
        self._unwrapped_yaw += np.arctan2(np.sin(yaw-self._unwrapped_yaw), np.cos(yaw-self._unwrapped_yaw))
        return DroneState(self.data.xpos[self._body_id],
                          self.data.qvel[self._qvel_adr:self._qvel_adr+3], self._unwrapped_yaw)

    def step(self, acceleration, yaw_rate) -> DroneState:
        """Hold a net world-acceleration command over control_dt and integrate.

        The desired force is m(a_cmd - gravity). Only its projection onto the
        *actual* body +z can be generated. Thrust and body torques are saturated.
        The state is advanced solely by mj_step, not the prediction model.
        """
        acceleration = vector3(acceleration)
        if not np.isfinite(yaw_rate):
            raise ValueError("yaw_rate must be finite")
        force_desired = self.mass * (acceleration - self.model.opt.gravity)
        for _ in range(self.substeps):
            rotation = self.data.xmat[self._body_id].reshape(3, 3).copy()
            omega_body = self.data.qvel[self._qvel_adr+3:self._qvel_adr+6].copy()
            self._yaw_reference += self.physics_dt * yaw_rate
            desired = _desired_rotation(force_desired, self._yaw_reference)
            # Heading changes while the desired thrust direction is fixed for
            # this outer step. Differentiate only this smooth yaw dependence.
            eps = 1e-5
            d_rotation_dyaw = (
                _desired_rotation(force_desired, self._yaw_reference+eps)
                - _desired_rotation(force_desired, self._yaw_reference-eps)
            ) / (2*eps)
            desired_omega = _vee(desired.T @ d_rotation_dyaw) * yaw_rate
            error_R = .5 * _vee(desired.T @ rotation - rotation.T @ desired)
            error_omega = omega_body - rotation.T @ desired @ desired_omega
            torque_requested = (-self.attitude_kp * error_R - self.attitude_kd * error_omega
                                + np.cross(omega_body, self.inertia * omega_body))
            torque_body = np.clip(torque_requested, -self.max_torque, self.max_torque)
            thrust_requested = float(force_desired @ rotation[:, 2])
            thrust = float(np.clip(thrust_requested, 0., self.max_thrust))
            self.data.qfrc_applied[:] = 0.
            mujoco.mj_applyFT(self.model, self.data, thrust * rotation[:, 2],
                             rotation @ torque_body, self.data.xipos[self._body_id],
                             self._body_id, self.data.qfrc_applied)
            mujoco.mj_step(self.model, self.data)
            # Refresh Cartesian body/camera poses after integration. mj_step's
            # derived Cartesian fields otherwise describe its pre-step state.
            mujoco.mj_forward(self.model, self.data)
            if not np.all(np.isfinite(self.data.qpos)) or not np.all(np.isfinite(self.data.qvel)):
                raise FloatingPointError("MuJoCo state became non-finite")
            saturated_axes = np.abs(torque_requested) > self.max_torque + 1e-12
            self._thrust_saturation_steps += int(thrust_requested < 0 or thrust_requested > self.max_thrust)
            self._torque_saturation_steps += int(np.any(saturated_axes))
            self._torque_saturation_axis_steps += saturated_axes
            self._physics_steps += 1
            self._last_thrust, self._last_requested_thrust = thrust, thrust_requested
            self._last_torque, self._last_requested_torque = torque_body.copy(), torque_requested.copy()
            self._max_applied_thrust = max(self._max_applied_thrust, thrust)
            self._max_abs_applied_torque = np.maximum(self._max_abs_applied_torque, np.abs(torque_body))
        return self.state()

    def set_car(self, car: CarState):
        """Update visual-only car pose; does not alter the drone state/dynamics."""
        self.data.mocap_pos[self._car_mocap_id] = [car.position[0], car.position[1], 0.]
        self.data.mocap_quat[self._car_mocap_id] = [np.cos(car.yaw/2), 0., 0., np.sin(car.yaw/2)]
        mujoco.mj_forward(self.model, self.data)

    def camera_coordinates(self, world_point):
        """Return actual normalized optical (X/Z,Y/Z) and depth Z in metres.

        Includes actual roll/pitch/yaw. Points with nonpositive depth return
        NaN coordinates; callers must count these as invisible, not centered.
        This projection does not perform occlusion tests or infer image size.
        """
        world_from_gl_camera = self.data.cam_xmat[self._camera_id].reshape(3, 3)
        optical = (world_from_gl_camera.T @ (
            vector3(world_point)-self.data.cam_xpos[self._camera_id])) * [1., -1., -1.]
        depth = float(optical[2])
        if depth <= 1e-8:
            return np.array([np.nan, np.nan]), depth
        return optical[:2] / depth, depth

    def diagnostics(self):
        rotation = self.data.xmat[self._body_id].reshape(3, 3)
        rpy = [np.arctan2(rotation[2, 1], rotation[2, 2]),
               np.arcsin(np.clip(-rotation[2, 0], -1., 1.)),
               np.arctan2(rotation[1, 0], rotation[0, 0])]
        qp = self._qpos_adr
        return {
            'plant': 'illustrative free rigid body with ideal collective thrust and body torques',
            'calibration': 'not rotor-calibrated or hardware-validated',
            'mass_kg': self.mass, 'inertia_kg_m2': self.inertia.tolist(),
            'control_dt_s': self.control_dt, 'physics_dt_s': self.physics_dt,
            'gravity_world_m_s2': self.model.opt.gravity.tolist(),
            'camera_tilt_deg': self.camera_tilt_deg, 'camera_offset_body_m': [0., 0., 0.],
            'thrust_limits_N': [0., self.max_thrust],
            'torque_limits_Nm': np.column_stack([-self.max_torque, self.max_torque]).tolist(),
            'torque_lower_body_Nm': (-self.max_torque).tolist(),
            'torque_upper_body_Nm': self.max_torque.tolist(),
            'attitude_kp_Nm': self.attitude_kp.tolist(),
            'attitude_kd_Nm_s': self.attitude_kd.tolist(),
            'quaternion_wxyz': self.data.qpos[qp+3:qp+7].tolist(),
            'euler_rpy_rad': [float(x) for x in rpy],
            'angular_velocity_body_rad_s': self.data.qvel[self._qvel_adr+3:self._qvel_adr+6].tolist(),
            'yaw_reference_rad': self._yaw_reference,
            'physics_steps': self._physics_steps,
            'thrust_saturation_steps': self._thrust_saturation_steps,
            'torque_saturation_steps': self._torque_saturation_steps,
            'torque_saturation_axis_steps': self._torque_saturation_axis_steps.tolist(),
            'last_thrust_N': self._last_thrust,
            'last_requested_thrust_N': self._last_requested_thrust,
            'last_torque_body_Nm': self._last_torque.tolist(),
            'last_requested_torque_body_Nm': self._last_requested_torque.tolist(),
            'max_applied_thrust_N': self._max_applied_thrust,
            'max_abs_applied_torque_body_Nm': self._max_abs_applied_torque.tolist(),
            'simulation_time_s': float(self.data.time),
            'limitations': ['No rotor mixing or motor dynamics', 'No aerodynamic drag or wind',
                            'Ideal state information', 'Camera ignores occlusion and image size',
                            'Car geometry is visual only; no car-drone collision forces'],
        }
