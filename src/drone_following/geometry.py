"""Full-attitude optical geometry in a right/down/forward camera frame."""
import casadi as ca
import numpy as np

from .inner_loop_model import _rotation as rotation
from .parameters import CAR_SIZE


def camera_mount(tilt):
    c, s = np.cos(tilt), np.sin(tilt)
    return ca.DM([[0., -s, c], [-1., 0., 0.], [0., -c, -s]])


def car_center(position):
    return position + ca.DM([0., 0., CAR_SIZE[2]/2])


def camera_rotation(state, camera):
    """Rotation mapping optical coordinates into world coordinates."""
    return rotation(state[7], state[8], state[6]) @ camera_mount(np.deg2rad(camera['tilt_deg']))


def optical_coordinates(state, point, camera):
    return camera_rotation(state, camera).T @ (point-state[:3])


def project(optical, camera):
    half_extents = np.tan(np.deg2rad([camera['fov_h_deg'], camera['fov_v_deg']])/2)
    return optical[:2] / (optical[2]*ca.DM(half_extents))


def ellipsoid_area(optical, camera_from_vehicle):
    """Physical pinhole-Jacobian area; callers must supply positive depth."""
    x, y, z = optical[0], optical[1], optical[2]
    jacobian = ca.vertcat(ca.horzcat(1/z, 0, -x/z**2),
                         ca.horzcat(0, 1/z, -y/z**2))
    axes = jacobian @ camera_from_vehicle @ ca.diag(ca.DM(CAR_SIZE/2))
    minors = ca.vertcat(*[axes[0, i]*axes[1, j]-axes[0, j]*axes[1, i]
                          for i, j in ((0, 1), (0, 2), (1, 2))])
    return np.pi*ca.sqrt(ca.sumsqr(minors))


def nominal_offset(camera):
    return np.array([-12., 0., 12*np.tan(np.deg2rad(camera['tilt_deg']))])


def reference_area(camera):
    state = np.zeros(13)
    state[:3] = nominal_offset(camera)
    optical = optical_coordinates(ca.DM(state), ca.DM.zeros(3), camera)
    return float(ellipsoid_area(optical, camera_rotation(ca.DM(state), camera).T))


def relative_position(position, center, yaw):
    return rotation(0., 0., yaw).T @ (position-center)


def relative_velocity(position, velocity, center, car_velocity, yaw_rate):
    delta = position-center
    return velocity-car_velocity-yaw_rate*ca.vertcat(-delta[1], delta[0], 0.)


def box_corners(position, yaw):
    half = CAR_SIZE/2
    local = np.array([[x, y, z] for x in (-half[0], half[0])
                      for y in (-half[1], half[1]) for z in (0., CAR_SIZE[2])])
    return local @ np.asarray(rotation(0., 0., yaw)).T + np.asarray(position)


def face_excursions(relative, lower, upper):
    r = np.asarray(relative)
    return np.maximum(np.r_[r-np.asarray(upper), np.asarray(lower)-r], 0.)
