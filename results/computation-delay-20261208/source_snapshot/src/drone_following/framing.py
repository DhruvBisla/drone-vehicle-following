"""Following-region and local ellipsoid-area geometry for a matched study.

Car messages retain their ground origin. Region and image targets use a declared
center height. Area is a local pinhole-Jacobian approximation, not a silhouette.
"""
import casadi as ca
import numpy as np


def camera_mount(tilt):
    """Body-from-optical rotation; tilt in radians, camera right/down/forward."""
    c, s = np.cos(tilt), np.sin(tilt)
    return np.array([[0., -s, c], [-1., 0., 0.], [0., -c, -s]])


def relative_position(position, ground_position, car_yaw, center_height):
    delta = position-ground_position-ca.DM([0., 0., center_height])
    c, s = ca.cos(car_yaw), ca.sin(car_yaw)
    return ca.vertcat(c*delta[0]+s*delta[1], -s*delta[0]+c*delta[1], delta[2])


def ellipsoid_area(optical_center, camera_from_vehicle, guarded=True):
    """Local projected area in normalized image coordinates (not pixels).

Guarded mode substitutes a smooth positive depth in the physical Jacobian;
it is a numerical surrogate, not the derivative of the guarded point projection.
The reference area must use the same convention as the objective. Evaluation
uses unguarded mode only when the physical object is in front of the camera.
Sum-of-squared minors avoids cancellation in det(B B.T).
"""
    x, y, z = optical_center[0], optical_center[1], optical_center[2]
    depth = .5*(z+ca.sqrt(z*z+.2**2))+.1 if guarded else z
    jacobian = ca.vertcat(ca.horzcat(1/depth, 0, -x/depth**2),
                         ca.horzcat(0, 1/depth, -y/depth**2))
    projected_axes = jacobian @ camera_from_vehicle @ ca.diag(ca.DM([2., .9, .75]))
    minors = ca.vertcat(*[projected_axes[0, i]*projected_axes[1, j]
                          -projected_axes[0, j]*projected_axes[1, i]
                          for i, j in ((0, 1), (0, 2), (1, 2))])
    return np.pi*ca.sqrt(ca.sumsqr(minors)+(1e-24 if guarded else 0.))


def reference_areas(distance, tilt_deg):
    mount = ca.DM(camera_mount(np.deg2rad(tilt_deg)))
    center = ca.DM([0., 0., distance])
    return {key: float(ellipsoid_area(center, mount.T, guarded=guard))
            for key, guard in (('surrogate', True), ('physical', False))}


def validate_region(region):
    names = ('preferred_min', 'preferred_max', 'outer_min', 'outer_max')
    if set(region) != set(names):
        raise ValueError('Region requires preferred_min/max and outer_min/max')
    values = {key: np.asarray(region[key], dtype=float) for key in names}
    if any(v.shape != (3,) or not np.all(np.isfinite(v)) for v in values.values()):
        raise ValueError('Region bounds must be finite 3-vectors')
    lo, hi, outer_lo, outer_hi = (values[k] for k in names)
    if not (np.all(lo < hi) and np.all(outer_lo < lo) and np.all(hi < outer_hi)):
        raise ValueError('Preferred region must lie strictly inside the outer region')
    return values


def validate_braking_guard(settings):
    if settings is None:
        return None
    if not isinstance(settings, dict) or set(settings) != {'deceleration_mps2', 'altitude_buffer_m'}:
        raise ValueError('Braking guard requires deceleration_mps2 and altitude_buffer_m')
    values = {k: float(v) for k, v in settings.items()}
    if (not all(np.isfinite(v) for v in values.values()) or
            not 0 < values['deceleration_mps2'] <= 6. or values['altitude_buffer_m'] < 0):
        raise ValueError('Require finite braking deceleration in (0,6] and nonnegative altitude buffer')
    return values


def vertical_braking_margin(altitude, vertical_velocity, settings):
    """Smooth heuristic reserve above the 2 m physical altitude floor.

    World-frame quantities; the design deceleration is not guaranteed actuator
    authority. The 0.01 m/s smoothing slightly overestimates downward speed.
    """
    downward = .5*(ca.sqrt(vertical_velocity**2+.01**2)-vertical_velocity)
    return altitude-2.-settings['altitude_buffer_m']-downward**2/(2*settings['deceleration_mps2'])
