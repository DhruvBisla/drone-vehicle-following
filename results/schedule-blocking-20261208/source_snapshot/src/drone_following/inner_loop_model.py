"""Continuous rigid-body predictor for this project's illustrative inner loop.

State: [world position(3), world velocity(3), yaw, roll, pitch,
        body angular velocity(3), integrated yaw reference].
Command: [net world acceleration(3), yaw-reference rate].

The geometry, PD gains, gyroscopic compensation and actuator clipping match
``MuJoCoPlant``. These are shared simulation design parameters, not identified
hardware properties. RK4 integrates a continuous controller; it does not copy
MuJoCo's discrete reference-update order or implicitfast integrator. The Euler
chart is singular at pitch = +/- pi/2. Clipping is only piecewise smooth.
No CasADi graph is constructed on module import.
"""
from numbers import Integral

import casadi as ca
import numpy as np


def _positive_scalar(value, name):
    if isinstance(value, (bool, np.bool_)):
        raise ValueError(f'{name} must be finite and positive')
    try:
        result = float(value)
    except (ValueError, TypeError, OverflowError) as error:
        raise ValueError(f'{name} must be finite and positive') from error
    if not np.isfinite(result) or result <= 0:
        raise ValueError(f'{name} must be finite and positive')
    return result


def _positive_vector(value, name):
    try:
        result = np.asarray(value, dtype=float)
    except (ValueError, TypeError) as error:
        raise ValueError(f'{name} must be a finite positive three-vector') from error
    if result.shape != (3,) or not np.all(np.isfinite(result)) or np.any(result <= 0):
        raise ValueError(f'{name} must be a finite positive three-vector')
    return result


def _rotation(roll, pitch, yaw):
    cr, sr, cp, sp = ca.cos(roll), ca.sin(roll), ca.cos(pitch), ca.sin(pitch)
    cy, sy = ca.cos(yaw), ca.sin(yaw)
    return ca.vertcat(
        ca.horzcat(cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
        ca.horzcat(sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
        ca.horzcat(-sp, cp*sr, cp*cr))


def _vee(skew):
    return ca.vertcat(skew[2, 1], skew[0, 2], skew[1, 0])


def _make_desired_kinematics():
    """Build exact ZYX desired rotation and body omega per yaw-reference rate.

    The zero-force fallback and normalization threshold match the plant.
    The yaw derivative holds the force fixed: acceleration step commands are
    not differentiated by the plant's attitude feedforward either.
    """
    force, yaw = ca.MX.sym('force_world', 3), ca.MX.sym('yaw_reference')
    squared = ca.dot(force, force)
    # A safe inactive branch avoids sqrt(0) in automatic differentiation.
    magnitude = ca.sqrt(ca.fmax(squared, 1e-18))
    b3 = ca.if_else(squared > 1e-18, force/magnitude, ca.DM([0., 0., 1.]))
    cy, sy = ca.cos(yaw), ca.sin(yaw)
    roll = ca.asin(ca.fmin(1., ca.fmax(-1., sy*b3[0]-cy*b3[1])))
    pitch = ca.atan2(cy*b3[0]+sy*b3[1], b3[2])
    desired = _rotation(roll, pitch, yaw)
    derivative = ca.reshape(ca.jacobian(ca.vec(desired), yaw), 3, 3)
    omega_per_rate = _vee(desired.T @ derivative)
    return ca.Function('inner_loop_desired_kinematics', [force, yaw],
                       [desired, omega_per_rate], ['force_world', 'yaw_reference'],
                       ['rotation', 'body_omega_per_yaw_rate'])


def _make_rhs(mass, inertia, max_thrust, max_torque, attitude_kp, attitude_kd, gravity, torque_smoothing_Nm=0.):
    x, u = ca.MX.sym('state', 13), ca.MX.sym('command', 4)
    rotation = _rotation(x[7], x[8], x[6])
    omega = x[9:12]
    force = mass*(u[:3]+ca.DM([0., 0., gravity]))
    desired, omega_per_rate = _make_desired_kinematics()(force, x[12])
    desired_omega = omega_per_rate*u[3]
    attitude_error = .5*_vee(desired.T @ rotation-rotation.T @ desired)
    angular_velocity_error = omega-rotation.T @ desired @ desired_omega
    gyroscopic = ca.cross(omega, ca.diag(ca.DM(inertia)) @ omega)
    requested_torque = (-ca.diag(ca.DM(attitude_kp)) @ attitude_error
                        -ca.diag(ca.DM(attitude_kd)) @ angular_velocity_error+gyroscopic)
    torque = ca.fmin(ca.fmax(requested_torque, -ca.DM(max_torque)), ca.DM(max_torque))
    if torque_smoothing_Nm > 0:
        # Smooth bounded approximation; pointwise torque error <= epsilon/2.
        eps2 = torque_smoothing_Nm**2
        limit = ca.DM(max_torque)
        torque = .5*(ca.sqrt((requested_torque+limit)**2+eps2)
                      -ca.sqrt((requested_torque-limit)**2+eps2))
    thrust = ca.fmin(ca.fmax(ca.dot(force, rotation[:, 2]), 0.), max_thrust)
    acceleration = thrust/mass*rotation[:, 2]-ca.DM([0., 0., gravity])
    angular_acceleration = (torque-gyroscopic)/ca.DM(inertia)
    sr, cr, cp = ca.sin(x[7]), ca.cos(x[7]), ca.cos(x[8])
    coupled = sr*omega[1]+cr*omega[2]
    # Standard body-omega to ZYX Euler rates, reordered as yaw, roll, pitch.
    euler_rate = ca.vertcat(coupled/cp,
                           omega[0]+ca.tan(x[8])*coupled,
                           cr*omega[1]-sr*omega[2])
    derivative = ca.vertcat(x[3:6], acceleration, euler_rate,
                           angular_acceleration, u[3])
    return ca.Function('inner_loop_continuous_rhs', [x, u], [derivative],
                       ['state', 'command'], ['derivative'])


def make_inner_loop_step(dt=.1, substeps=5, *, mass=1., inertia=(.02, .02, .04),
                         max_thrust=25., max_torque=(.8, .8, .3),
                         attitude_kp=(2., 2., 1.), attitude_kd=(.35, .35, .25),
                         gravity=9.81, torque_smoothing_Nm=0.):
    """Return ``Function(state13, command4) -> next_state13`` using RK4.

    ``torque_smoothing_Nm=0`` retains exact clipping. Positive epsilon uses
    a smooth bounded predictor approximation with pointwise torque error at
    most epsilon/2; it never changes the MuJoCo plant.
    ``substeps=5`` gives 20 ms integration intervals at the default 100 ms
    control period. This is a numerical design choice, not the plant's 2 ms
    physics interval. Held commands leave the yaw reference continuous across
    steps; callers must supply its measured simulated value and body omega.
    All parameters are validated before graph construction. Nested MX function
    calls keep the outer horizon graph compact without expanding RK4 stages.
    """
    dt = _positive_scalar(dt, 'dt')
    if isinstance(substeps, (bool, np.bool_)) or not isinstance(substeps, Integral) or substeps < 1:
        raise ValueError('substeps must be a positive integer')
    mass = _positive_scalar(mass, 'mass')
    max_thrust = _positive_scalar(max_thrust, 'max_thrust')
    gravity = _positive_scalar(gravity, 'gravity')
    inertia = _positive_vector(inertia, 'inertia')
    if 2*np.max(inertia) > np.sum(inertia)+1e-12:
        raise ValueError('principal moments must satisfy the inertia triangle inequalities')
    max_torque = _positive_vector(max_torque, 'max_torque')
    attitude_kp = _positive_vector(attitude_kp, 'attitude_kp')
    attitude_kd = _positive_vector(attitude_kd, 'attitude_kd')
    if isinstance(torque_smoothing_Nm, (bool, np.bool_)):
        raise ValueError("Torque smoothing must be finite and nonnegative")
    try:
        torque_smoothing_Nm = float(torque_smoothing_Nm)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError("Torque smoothing must be finite and nonnegative") from error
    if not np.isfinite(torque_smoothing_Nm) or torque_smoothing_Nm < 0:
        raise ValueError("Torque smoothing must be finite and nonnegative")
    rhs = _make_rhs(mass, inertia, max_thrust, max_torque, attitude_kp, attitude_kd, gravity, torque_smoothing_Nm)
    x, u = ca.MX.sym('state', 13), ca.MX.sym('command', 4)
    h = dt/int(substeps)
    k1 = rhs(x, u)
    k2 = rhs(x+h/2*k1, u)
    k3 = rhs(x+h/2*k2, u)
    k4 = rhs(x+h*k3, u)
    rk4 = ca.Function('inner_loop_rk4_substep', [x, u], [x+h/6*(k1+2*k2+2*k3+k4)])
    next_state = x
    for _ in range(int(substeps)):
        next_state = rk4(next_state, u)
    return ca.Function('inner_loop_step', [x, u], [next_state],
                       ['state', 'command'], ['next_state'])
