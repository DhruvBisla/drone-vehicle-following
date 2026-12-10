"""Physical camera and following metrics for recorded actual states."""
import casadi as ca
import numpy as np

from .geometry import (box_corners, camera_rotation, car_center, ellipsoid_area,
                       face_excursions, optical_coordinates, project, reference_area,
                       relative_position, rotation)


def sample_metrics(state, car, cfg):
    x, center = ca.DM(state), car_center(ca.DM(car.position))
    camera = cfg['camera']
    optical = np.asarray(optical_coordinates(x, center, camera)).ravel()
    valid = bool(np.isfinite(optical).all() and optical[2] > 0.)
    image, area = np.full(2, np.nan), np.nan
    if valid:
        image = np.asarray(project(ca.DM(optical), camera)).ravel()
        area = float(ellipsoid_area(ca.DM(optical), camera_rotation(x, camera).T @ rotation(0., 0., car.yaw)))
        valid = bool(np.isfinite(image).all() and np.isfinite(area))
    corners = np.array([np.asarray(optical_coordinates(x, ca.DM(p), camera)).ravel()
                        for p in box_corners(car.position, car.yaw)])
    corner_valid = bool(np.isfinite(corners).all() and np.all(corners[:, 2] > 0.))
    visible = False
    if corner_valid:
        half = np.tan(np.deg2rad([camera['fov_h_deg'], camera['fov_v_deg']])/2)
        visible = bool(np.all(np.abs(corners[:, :2]/corners[:, 2:3]) <= half))
    relative = np.asarray(relative_position(x[:3], center, car.yaw)).ravel()
    result = dict(image_center=image, image_area=area, projection_valid=valid,
                  corner_projection_valid=corner_valid, whole_car_visible=visible,
                  center_depth=float(optical[2]), relative_position=relative,
                  separation=float(np.linalg.norm(np.asarray(state)[:3]-car.position)))
    for prefix in ('preferred', 'outer'):
        result[prefix+'_excursions'] = face_excursions(relative, cfg['region'][prefix+'_min'], cfg['region'][prefix+'_max'])
    return result


def state_margins(state, car, cfg):
    z = float(optical_coordinates(ca.DM(state), car_center(ca.DM(car.position)), cfg['camera'])[2])
    return np.array([state[2]-cfg['min_altitude_m'],
                     cfg['max_speed_mps']-np.linalg.norm(state[3:6]),
                     np.deg2rad(cfg['max_tilt_deg'])-np.max(np.abs(state[7:9])),
                     z-cfg['min_depth_m']])


def summarize(arrays, cfg):
    valid = arrays['projection_valid']
    # A scalar aggregate is deliberately unavailable if any sample is invalid.
    # Counts and per-sample validity remain available alongside the raw arrays.
    all_valid = bool(valid.all())
    rms = lambda values: float(np.sqrt(np.mean(np.asarray(values)**2)))
    result = dict(samples=len(valid), invalid_projection_samples=int((~valid).sum()),
                  invalid_corner_projection_samples=int((~arrays['corner_projection_valid']).sum()),
                  whole_car_visible_fraction=float(arrays['whole_car_visible'].mean()),
                  center_image_rms=rms(np.linalg.norm(arrays['image_center'], axis=1)) if all_valid else None,
                  area_relative_error_rms=rms(arrays['image_area']/reference_area(cfg['camera'])-1.) if all_valid else None,
                  reference_image_area=reference_area(cfg['camera']),
                  minimum_separation_m=float(arrays['separation'].min()),
                  minimum_center_depth_m=float(arrays['center_depth'].min()))
    for prefix in ('preferred', 'outer'):
        excursion = np.linalg.norm(arrays[prefix+'_excursions'], axis=1)
        result[prefix+'_excursion_rms_m'] = rms(excursion)
        result[prefix+'_excursion_max_m'] = float(excursion.max())
        result[prefix+'_outside_fraction'] = float(np.mean(excursion > 1e-5))
    if len(arrays['inputs']):
        changes = np.diff(np.vstack([np.zeros(4), arrays['inputs']]), axis=0)
        result['command_change_rms'] = np.sqrt(np.mean(changes**2, axis=0)).tolist()
        result['optimized_preferred_slack_max_m'] = float(arrays['preferred_slack'].max())
        result['optimized_outer_slack_max_m'] = float(arrays['outer_slack'].max())
    return result
