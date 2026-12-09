"""Realized center/region/area metrics; physical projection, no depth guard."""
import numpy as np

from .framing import camera_mount, reference_areas, validate_region, validate_braking_guard


def evaluate_framing(arrays, cfg):
    settings = cfg['framing_mpc']
    bounds = validate_region(settings['following_region'])
    x, car = arrays['drone'], arrays['car']
    center = car[:, :3]+[0., 0., settings['target_height_m']]
    delta = x[:, :3]-center
    c, s = np.cos(car[:, 6]), np.sin(car[:, 6])
    relative = np.column_stack([c*delta[:, 0]+s*delta[:, 1], -s*delta[:, 0]+c*delta[:, 1], delta[:, 2]])
    distances = {}
    for name in ('preferred', 'outer'):
        violation = np.maximum(bounds[f'{name}_min']-relative, 0.)+np.maximum(relative-bounds[f'{name}_max'], 0.)
        distances[name] = np.linalg.norm(violation, axis=1)
    w, qx, qy, qz = arrays['quaternion_wxyz'].T
    rotation = np.stack([1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*w), 2*(qx*qz+qy*w),
                         2*(qx*qy+qz*w), 1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*w),
                         2*(qx*qz-qy*w), 2*(qy*qz+qx*w), 1-2*(qx*qx+qy*qy)], axis=-1).reshape(-1, 3, 3)
    mount = camera_mount(np.deg2rad(cfg['mpc']['cam_tilt_deg']))
    camera_from_world = np.einsum('ij,njk->nik', mount.T, rotation.transpose(0, 2, 1))
    xyz = np.einsum('nij,nj->ni', camera_from_world, center-x[:, :3])
    yaw_rotation = np.zeros_like(rotation)
    yaw_rotation[:, 0, 0] = c; yaw_rotation[:, 0, 1] = -s
    yaw_rotation[:, 1, 0] = s; yaw_rotation[:, 1, 1] = c; yaw_rotation[:, 2, 2] = 1.
    axes = (camera_from_world @ yaw_rotation)*np.array([2., .9, .75])
    positive = xyz[:, 2] > 1e-6
    object_positive = xyz[:, 2]-np.linalg.norm(axes[:, 2, :], axis=1) > 1e-6
    uv = np.full((len(x), 2), np.nan); uv[positive] = xyz[positive, :2]/xyz[positive, 2, None]
    area = np.full(len(x), np.nan)
    for k in np.flatnonzero(object_positive):
        a, b, z = xyz[k]
        jacobian = np.array([[1/z, 0., -a/z**2], [0., 1/z, -b/z**2]])
        projected = jacobian @ axes[k]
        area[k] = np.pi*np.linalg.norm(np.cross(projected[0], projected[1]))
    references = reference_areas(cfg['mpc']['d_ref'], cfg['mpc']['cam_tilt_deg'])
    valid_area = area[object_positive]
    fov = np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'], cfg['mpc']['fov_v_deg']])/2)
    rms = lambda a: float(np.sqrt(np.mean(np.asarray(a)**2))) if np.size(a) else None
    metrics = {
        'framing_center_standoff_rmse_m': rms(np.linalg.norm(delta, axis=1)-cfg['mpc']['d_ref']),
        'framing_min_center_distance_m': float(np.linalg.norm(delta, axis=1).min()),
        'framing_preferred_region_outside_fraction': float(np.mean(distances['preferred'] > 1e-5)),
        'framing_preferred_region_distance_rms_m': rms(distances['preferred']),
        'framing_outer_region_outside_fraction': float(np.mean(distances['outer'] > 1e-5)),
        'framing_outer_region_max_violation_m': float(distances['outer'].max()),
        'framing_center_out_of_fov_fraction': float(np.mean(~(positive & np.all(np.abs(uv) <= fov, axis=1)))),
        'framing_center_image_rms_fov_normalized': rms(np.linalg.norm(uv[positive]/fov, axis=1)),
        'framing_area_relative_error_rms_valid_only': rms(valid_area/references['physical']-1.),
        'framing_area_valid_fraction': float(np.mean(object_positive)),
        'framing_area_mean_image_fraction_valid_only': float(np.mean(valid_area)/(4*np.prod(fov))) if len(valid_area) else None,
        'framing_reference_area': references,
        'framing_metric_scope': 'Car-center region/distance/image metrics use actual attitude. Ellipse area is a local Jacobian approximation, unguarded, and evaluated only for fully positive-depth ellipsoids. Legacy standoff/image metrics remain ground-reference based.'
    }
    arrays.update(framing_relative_position=relative, framing_center_uv=uv,
                  framing_center_depth=xyz[:, 2], framing_ellipsoid_area=area)
    guard = validate_braking_guard(settings.get('vertical_braking_guard'))
    if guard is not None:
        downward = .5*(np.sqrt(x[:, 5]**2+.01**2)-x[:, 5])
        margin = x[:, 2]-2.-guard['altitude_buffer_m']-downward**2/(2*guard['deceleration_mps2'])
        arrays['framing_vertical_braking_margin_m'] = margin
        metrics.update(framing_vertical_braking_min_margin_m=float(margin.min()),
                       framing_vertical_braking_violation_fraction=float(np.mean(margin < -1e-5)))
    return metrics
