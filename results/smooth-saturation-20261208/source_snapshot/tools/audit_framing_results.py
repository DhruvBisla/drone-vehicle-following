"""Audit saved framing studies independently of their metric/geometry helpers.

Reuses the existing log, communication and MuJoCo reintegration checks, then
recomputes center/region/ellipsoid metrics with NumPy covariance projection.
Accepted predicted hard constraints are checked against the stored car forecast.
Partial runs can pass data integrity; they remain explicitly marked incomplete.
No optimizer is rerun and no rejected solver iterate is applied.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np

import audit_tracking_results as base

CONTROLLERS = {'framing_fixed', 'framing_region', 'framing_region_area'}
SEMI_AXES = np.array([2., .9, .75])


def rotation_yaw(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def rotation_rpy(roll, pitch, yaw):
    c, s = np.cos(roll), np.sin(roll)
    rx = np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])
    c, s = np.cos(pitch), np.sin(pitch)
    ry = np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])
    return rotation_yaw(yaw) @ ry @ rx


def rotation_quaternion(quaternion):
    """Rotate basis vectors via quaternion vector cross products."""
    scalar, vector = quaternion[0], quaternion[1:]
    return np.column_stack([e + 2*scalar*np.cross(vector, e)
                            + 2*np.cross(vector, np.cross(vector, e))
                            for e in np.eye(3)])


def optical_from_body(tilt_deg):
    angle = np.deg2rad(tilt_deg)
    # Rows: optical right, down, forward expressed in body coordinates.
    return np.array([[0., -1., 0.], [-np.sin(angle), 0., -np.cos(angle)],
                     [np.cos(angle), 0., -np.sin(angle)]])


def area_covariance(xyz, camera_from_car, guarded=False):
    x, y, physical_depth = xyz
    depth = (.5*(physical_depth+np.sqrt(physical_depth**2+.2**2))+.1
             if guarded else physical_depth)
    covariance = camera_from_car @ np.diag(SEMI_AXES**2) @ camera_from_car.T
    jacobian = np.array([[1/depth, 0., -x/depth**2], [0., 1/depth, -y/depth**2]])
    image_shape = jacobian @ covariance @ jacobian.T
    determinant = float(np.linalg.det(image_shape))
    if determinant < -1e-13:
        raise ValueError('Negative projected ellipsoid covariance determinant')
    return np.pi*np.sqrt(max(0., determinant)+(1e-24 if guarded else 0.))


def independent_braking_guard(settings):
    """Validate the optional empirical reserve without using controller helpers."""
    if settings is None:
        return None
    keys = {'deceleration_mps2', 'altitude_buffer_m'}
    if not isinstance(settings, dict) or set(settings) != keys:
        raise ValueError('Vertical braking guard requires exactly deceleration_mps2 and altitude_buffer_m')
    try:
        deceleration, buffer = float(settings['deceleration_mps2']), float(settings['altitude_buffer_m'])
    except (TypeError, ValueError) as error:
        raise ValueError('Vertical braking guard values must be numeric') from error
    if not (np.isfinite(deceleration) and 0. < deceleration <= 6.
            and np.isfinite(buffer) and buffer >= 0.):
        raise ValueError('Vertical braking guard requires deceleration in (0,6] and nonnegative finite buffer')
    return {'deceleration_mps2': deceleration, 'altitude_buffer_m': buffer}


def independent_braking_margin(altitude, vertical_velocity, guard):
    """World-altitude reserve; the design deceleration is not guaranteed authority."""
    velocity = np.asarray(vertical_velocity)
    downward_speed = (np.hypot(velocity, .01)-velocity)/2
    stopping_distance = downward_speed*downward_speed/(2*guard['deceleration_mps2'])
    return np.asarray(altitude)-2.-guard['altitude_buffer_m']-stopping_distance


def independent_framing(arrays, cfg):
    settings, geometry = cfg['framing_mpc'], cfg['mpc']
    bounds = settings['following_region']
    mount = optical_from_body(geometry['cam_tilt_deg'])
    fov = np.tan(np.deg2rad([geometry['fov_h_deg'], geometry['fov_v_deg']])/2)
    x, car, quaternion = arrays['drone'], arrays['car'], arrays['quaternion_wxyz']
    relative, optical, areas, corner_uv, corner_depth = [], [], [], [], []
    local_corners = np.array([[a, b, c] for a in (-2., 2.) for b in (-.9, .9) for c in (0., 1.5)])
    for state, target, quat in zip(x, car, quaternion):
        center = target[:3]+[0., 0., settings['target_height_m']]
        target_rotation = rotation_yaw(target[6])
        relative.append(target_rotation.T @ (state[:3]-center))
        camera_from_world = mount @ rotation_quaternion(quat).T
        xyz = camera_from_world @ (center-state[:3])
        optical.append(xyz)
        camera_from_car = camera_from_world @ target_rotation
        shape = camera_from_car @ np.diag(SEMI_AXES**2) @ camera_from_car.T
        object_positive = xyz[2]-np.sqrt(shape[2, 2]) > 1e-6
        areas.append(area_covariance(xyz, camera_from_car) if object_positive else np.nan)
        corners = local_corners @ target_rotation.T+target[:3]
        corner_xyz = (corners-state[:3]) @ camera_from_world.T
        projection = np.full((8, 2), np.nan)
        valid = corner_xyz[:, 2] > 1e-6
        projection[valid] = corner_xyz[valid, :2]/corner_xyz[valid, 2, None]
        corner_uv.append(projection); corner_depth.append(corner_xyz[:, 2])
    relative, optical, areas, corner_uv, corner_depth = map(np.asarray, (relative, optical, areas, corner_uv, corner_depth))
    center = car[:, :3]+[0., 0., settings['target_height_m']]
    center_distance = np.linalg.norm(x[:, :3]-center, axis=1)
    valid = optical[:, 2] > 1e-6
    uv = np.full((len(x), 2), np.nan)
    uv[valid] = optical[valid, :2]/optical[valid, 2, None]
    region_distance = {kind: np.linalg.norm(relative-np.clip(relative, bounds[f'{kind}_min'], bounds[f'{kind}_max']), axis=1)
                       for kind in ('preferred', 'outer')}
    reference_xyz = np.array([0., 0., geometry['d_ref']])
    reference = {key: float(area_covariance(reference_xyz, mount, guarded=guard))
                 for key, guard in (('physical', False), ('surrogate', True))}
    area_valid = np.isfinite(areas)
    values = areas[area_valid]
    metrics = {
        'framing_center_standoff_rmse_m': base.rms(center_distance-geometry['d_ref']),
        'framing_min_center_distance_m': float(center_distance.min()),
        'framing_preferred_region_outside_fraction': float(np.mean(region_distance['preferred'] > 1e-5)),
        'framing_preferred_region_distance_rms_m': base.rms(region_distance['preferred']),
        'framing_outer_region_outside_fraction': float(np.mean(region_distance['outer'] > 1e-5)),
        'framing_outer_region_max_violation_m': float(region_distance['outer'].max()),
        'framing_center_out_of_fov_fraction': float(np.mean(~(valid & np.all(np.abs(uv) <= fov, axis=1)))),
        'framing_center_image_rms_fov_normalized': base.rms(np.linalg.norm(uv[valid]/fov, axis=1)),
        'framing_area_relative_error_rms_valid_only': base.rms(values/reference['physical']-1.),
        'framing_area_valid_fraction': float(np.mean(area_valid)),
        'framing_area_mean_image_fraction_valid_only': float(np.mean(values)/(4*np.prod(fov))) if len(values) else None,
    }
    derived = {'framing_relative_position': relative, 'framing_center_uv': uv,
               'framing_center_depth': optical[:, 2], 'framing_ellipsoid_area': areas,
               'car_corner_uv': corner_uv, 'car_corner_depth': corner_depth}
    guard = independent_braking_guard(settings.get('vertical_braking_guard'))
    if guard is not None:
        # Include every actual state, including initial and final samples. A
        # negative realized reserve is an observation, not an integrity error.
        margins = independent_braking_margin(x[:, 2], x[:, 5], guard)
        derived['framing_vertical_braking_margin_m'] = margins
        metrics.update(framing_vertical_braking_min_margin_m=float(margins.min()),
                       framing_vertical_braking_violation_fraction=float(np.mean(margins < -1e-5)))
    return metrics, reference, derived


def compare_framing(name, result, arrays, cfg, check):
    metrics, reference, derived = independent_framing(arrays, cfg)
    errors = {}
    for key, values in derived.items():
        check.close(values, arrays[key], f'{name}: independent {key}', atol=1e-9, equal_nan=True)
        finite = np.isfinite(values) & np.isfinite(arrays[key])
        errors[key] = float(np.max(np.abs(values[finite]-arrays[key][finite]))) if np.any(finite) else None
    for key, value in metrics.items():
        if value is None:
            check.require(result[key] is None, f'{name}: independent {key} None mismatch')
        else:
            check.close(value, result[key], f'{name}: independent {key}', atol=1e-9)
    for key, value in reference.items():
        check.close(value, result['framing_reference_area'][key], f'{name}: {key} area reference', atol=1e-12)
    return {'independently_recomputed_metrics': metrics, 'independent_reference_areas': reference,
            'maximum_array_discrepancy': errors}


def check_predicted_constraints(name, arrays, logs, cfg, check):
    settings, geometry = cfg['framing_mpc'], cfg['mpc']
    lower = np.array(settings['following_region']['outer_min'])
    upper = np.array(settings['following_region']['outer_max'])
    preferred_lower = np.array(settings['following_region']['preferred_min'])
    preferred_upper = np.array(settings['following_region']['preferred_max'])
    tol = cfg['constraint_tolerance']
    mount = optical_from_body(geometry['cam_tilt_deg'])
    fov = np.tan(np.deg2rad([geometry['fov_h_deg'], geometry['fov_v_deg']])/2)
    local_corners = np.array([[a, b, c] for a in (-2., 2.) for b in (-.9, .9) for c in (0., 1.5)])
    outer_mode = settings.get('outer_constraint_mode', 'hard')
    check.require(outer_mode in ('hard', 'soft'), f'{name}: invalid configured outer mode')
    expected_outer_weight = settings.get('outer_slack_weight', 1000.)
    guard = independent_braking_guard(settings.get('vertical_braking_guard'))
    configured_braking_mode = settings.get('braking_constraint_mode', 'hard')
    check.require(configured_braking_mode in ('hard', 'soft'), f'{name}: invalid configured braking mode')
    check.require(guard is not None or configured_braking_mode == 'hard',
                  f'{name}: soft braking mode requires a guard')
    braking_mode = configured_braking_mode if guard is not None else None
    expected_braking_weight = settings.get('braking_slack_weight', 1000.)
    valid_braking_weight = (isinstance(expected_braking_weight, (int, float))
                            and np.isfinite(expected_braking_weight) and expected_braking_weight > 0.)
    check.require(valid_braking_weight, f'{name}: invalid configured braking slack weight')
    minimum_braking_margin, minimum_initial_braking_margin = None, None
    maximum_braking_log_error = None
    minimum_braking_slack, maximum_braking_slack, minimum_braking_relaxed_margin = None, None, None
    braking_prediction_samples, negative_braking_prediction_samples = 0, 0
    maximum_outer, minimum_depth, maximum_soft_face_gap, maximum_region_gap = 0., None, 0., 0.
    maximum_outer_slack, maximum_uncovered_outer_gap = 0., 0.
    minimum_outer_slack = None
    outer_face_maxima = np.zeros(6)
    outer_prediction_samples, outside_outer_prediction_samples = 0, 0
    prediction_model = cfg.get('tracking_mpc', {}).get('prediction_model', 'attitude_lag')
    prediction_dimension = 13 if prediction_model == 'inner_loop' else 9
    for k, (prediction, car_prediction) in enumerate(zip(arrays['drone_predictions'], arrays['car_predictions'])):
        check.close(prediction[7:9, 0], arrays['euler_rpy_rad'][k, :2], f'{name}: initial predicted roll/pitch {k}', atol=tol)
        solver = logs[k]['solver']
        check.require(solver.get('prediction_model', 'attitude_lag') == prediction_model,
                      f'{name}: prediction model disagrees at {k}')
        check.require(solver.get('prediction_state_dim', 9) == prediction_dimension,
                      f'{name}: prediction state dimension disagrees at {k}')
        check.require(solver['following_objective'] == ('fixed' if name.startswith('framing_fixed--') else 'region'), f'{name}: wrong objective label at {k}')
        check.require(solver['image_area_weight'] == (1. if name.startswith('framing_region_area--') else 0.), f'{name}: wrong area weight at {k}')
        check.require(solver['visibility_target'] == 'box', f'{name}: wrong visibility target at {k}')
        check.require(solver.get('outer_constraint_mode', 'hard') == outer_mode,
                      f'{name}: outer constraint mode disagrees at {k}')
        check.require(solver.get('vertical_braking_guard') == guard,
                      f'{name}: vertical braking guard disagrees at {k}')
        check.require(solver.get('braking_constraint_mode', 'hard' if guard is not None else None) == braking_mode,
                      f'{name}: vertical braking constraint mode disagrees at {k}')
        if braking_mode != 'soft':
            for key in ('braking_slack_weight', 'prediction_vertical_braking_slack_m',
                        'prediction_vertical_braking_slack_max_m'):
                check.require(solver.get(key) is None, f'{name}: non-soft braking mode has {key} at {k}')
        if guard is None:
            check.require(solver.get('prediction_min_vertical_braking_margin_m') is None,
                          f'{name}: disabled vertical guard has a predicted margin at {k}')
        else:
            margins = independent_braking_margin(prediction[2, 1:], prediction[5, 1:], guard)
            minimum = float(np.min(margins))
            check.require(np.all(np.isfinite(margins)), f'{name}: nonfinite predicted vertical braking reserve at {k}')
            braking_prediction_samples += len(margins)
            negative_braking_prediction_samples += int(np.count_nonzero(margins < -tol))
            if braking_mode == 'hard':
                check.require(minimum >= -tol, f'{name}: predicted vertical braking reserve at {k}')
            elif braking_mode == 'soft':
                saved_braking = np.asarray(solver.get('prediction_vertical_braking_slack_m'), dtype=float)
                correct_shape = saved_braking.shape == (cfg['horizon'],)
                check.require(correct_shape, f'{name}: vertical braking slack must have shape (N,) at {k}')
                if correct_shape:
                    finite = bool(np.all(np.isfinite(saved_braking)))
                    check.require(finite, f'{name}: nonfinite vertical braking slack at {k}')
                    check.require(finite and np.all(saved_braking >= -tol), f'{name}: negative vertical braking slack at {k}')
                    if finite:
                        # The saved length-N vector corresponds to stages 1…N.
                        # A maximum slack cannot cover a deficit at another stage.
                        relaxed_minimum = float(np.min(margins+saved_braking))
                        check.require(relaxed_minimum >= -tol,
                                      f'{name}: vertical braking deficit exceeds its own stage slack at {k}')
                        minimum_braking_relaxed_margin = (relaxed_minimum if minimum_braking_relaxed_margin is None
                                                          else min(minimum_braking_relaxed_margin, relaxed_minimum))
                        slack_minimum, slack_maximum = float(saved_braking.min()), float(saved_braking.max())
                        minimum_braking_slack = slack_minimum if minimum_braking_slack is None else min(minimum_braking_slack, slack_minimum)
                        maximum_braking_slack = slack_maximum if maximum_braking_slack is None else max(maximum_braking_slack, slack_maximum)
                        recorded_max = solver.get('prediction_vertical_braking_slack_max_m')
                        scalar = isinstance(recorded_max, (int, float)) and np.isfinite(recorded_max)
                        check.require(scalar, f'{name}: invalid logged vertical braking slack maximum at {k}')
                        if scalar:
                            check.close(slack_maximum, recorded_max, f'{name}: vertical braking slack maximum disagrees at {k}', atol=1e-10)
                recorded_weight = solver.get('braking_slack_weight')
                scalar = isinstance(recorded_weight, (int, float)) and np.isfinite(recorded_weight)
                check.require(scalar, f'{name}: invalid logged vertical braking slack weight at {k}')
                if scalar and valid_braking_weight:
                    check.close(recorded_weight, expected_braking_weight, f'{name}: vertical braking slack weight disagrees at {k}', atol=1e-10)
            recorded = solver.get('prediction_min_vertical_braking_margin_m')
            scalar = isinstance(recorded, (int, float)) and np.isfinite(recorded)
            check.require(scalar, f'{name}: invalid logged vertical braking minimum at {k}')
            if scalar:
                check.close(minimum, recorded, f'{name}: vertical braking minimum disagrees at {k}', atol=1e-9)
                error = abs(minimum-recorded)
                maximum_braking_log_error = error if maximum_braking_log_error is None else max(maximum_braking_log_error, error)
            minimum_braking_margin = minimum if minimum_braking_margin is None else min(minimum_braking_margin, minimum)
            # The measured initial state is fixed, so its reserve is diagnosed
            # separately and must not be included in the future-stage minimum.
            initial = float(independent_braking_margin(prediction[2, 0], prediction[5, 0], guard))
            minimum_initial_braking_margin = initial if minimum_initial_braking_margin is None else min(minimum_initial_braking_margin, initial)
        outer_slack = None
        if outer_mode == 'soft':
            saved_outer = np.asarray(solver.get('prediction_outer_slack_faces_m'), dtype=float)
            correct_shape = saved_outer.shape == (6, cfg['horizon'])
            check.require(correct_shape, f'{name}: outer slack must have shape (6,N) at {k}')
            if correct_shape:
                finite = bool(np.all(np.isfinite(saved_outer)))
                check.require(finite, f'{name}: nonfinite outer slack at {k}')
                check.require(finite and np.all(saved_outer >= -tol), f'{name}: negative outer slack at {k}')
                if finite:
                    outer_slack = saved_outer
                    check.close(float(saved_outer.max()), solver.get('prediction_outer_slack_max_m'),
                                f'{name}: outer slack maximum disagrees at {k}', atol=1e-10)
                    maximum_outer_slack = max(maximum_outer_slack, float(saved_outer.max()))
                    minimum_outer_slack = (float(saved_outer.min()) if minimum_outer_slack is None
                                           else min(minimum_outer_slack, float(saved_outer.min())))
            check.close(solver.get('outer_slack_weight'), expected_outer_weight,
                        f'{name}: outer slack weight disagrees at {k}', atol=1e-10)
        else:
            for key in ('prediction_outer_slack_faces_m', 'prediction_outer_slack_max_m', 'outer_slack_weight'):
                check.require(solver.get(key) is None, f'{name}: hard mode has {key} at {k}')
        slack = solver['prediction_slack_max']
        check.require(all(np.isfinite(v) and v >= -tol for v in slack.values()), f'{name}: invalid shared slack at {k}')
        if solver['following_objective'] == 'region':
            region_slack = solver['prediction_region_slack_max_m']
            check.require(np.isfinite(region_slack) and region_slack >= -tol, f'{name}: invalid region slack at {k}')
        else:
            region_slack = None
            check.require(solver['prediction_region_slack_max_m'] is None, f'{name}: unexpected region slack at {k}')
        outer_violation, outer_gap, depth_gap, soft_fov_gap, soft_depth_gap, soft_distance_gap, region_gap = [], [], [], [], [], [], []
        for j in range(1, prediction.shape[1]):
            state, target = prediction[:, j], car_prediction[j]
            target_rotation = rotation_yaw(target[6])
            center = target[:3]+[0., 0., settings['target_height_m']]
            relative = target_rotation.T @ (state[:3]-center)
            # Same face order as the saved controller slack: +x,+y,+z,-x,-y,-z.
            outer_faces = np.r_[relative-upper, lower-relative]
            outer_violation.append(float(outer_faces.max()))
            outer_face_maxima = np.maximum(outer_face_maxima, outer_faces)
            outer_prediction_samples += 1
            outside_outer_prediction_samples += bool(outer_faces.max() > tol)
            if outer_slack is not None:
                # Never replace this stage/face check with a horizon maximum:
                # a large slack on a different face must not hide a violation.
                outer_gap.append(float(np.max(outer_faces-outer_slack[:, j-1])))
            camera_from_world = mount @ rotation_rpy(state[7], state[8], state[6]).T
            center_optical = camera_from_world @ (center-state[:3])
            depth_gap.append(settings['min_center_depth_m']-center_optical[2])
            minimum_depth = float(center_optical[2]) if minimum_depth is None else min(minimum_depth, float(center_optical[2]))
            corners = local_corners @ target_rotation.T+target[:3]
            optical = (corners-state[:3]) @ camera_from_world.T
            faces = np.abs(optical[:, :2])/(geometry['d_ref']*fov)-geometry['fov_margin']*optical[:, 2, None]/geometry['d_ref']
            soft_fov_gap.append(float(faces.max())-slack['fov_normalized'])
            soft_depth_gap.append(float((.8-optical[:, 2]/geometry['d_min']).max())-slack['depth_normalized'])
            distance_gap = 1.-np.sum((state[:3]-target[:3])**2)/geometry['d_min']**2
            soft_distance_gap.append(float(distance_gap)-slack['distance_normalized'])
            if region_slack is not None:
                region_gap.append(max(float(np.max(preferred_lower-relative)), float(np.max(relative-preferred_upper)))-region_slack)
        maximum_outer = max(maximum_outer, max(outer_violation, default=0.))
        maximum_soft_face_gap = max(maximum_soft_face_gap, max(soft_fov_gap, default=0.))
        maximum_region_gap = max(maximum_region_gap, max(region_gap, default=0.))
        maximum_uncovered_outer_gap = max(maximum_uncovered_outer_gap, max(outer_gap, default=0.))
        if outer_mode == 'hard':
            check.require(max(outer_violation, default=0.) <= tol, f'{name}: predicted hard outer region at {k}')
        elif outer_slack is not None:
            check.require(max(outer_gap, default=0.) <= tol,
                          f'{name}: predicted outer violation exceeds its own face/stage slack at {k}')
        check.require(max(depth_gap, default=0.) <= tol, f'{name}: predicted hard center depth at {k}')
        check.require(max(soft_fov_gap, default=0.) <= tol, f'{name}: FOV violation exceeds logged maximum slack at {k}')
        check.require(max(soft_depth_gap, default=0.) <= tol, f'{name}: depth violation exceeds logged maximum slack at {k}')
        check.require(max(soft_distance_gap, default=0.) <= tol, f'{name}: distance violation exceeds logged maximum slack at {k}')
        check.require(max(region_gap, default=0.) <= tol, f'{name}: region violation exceeds logged maximum slack at {k}')
    return {'outer_constraint_mode': outer_mode,
            'maximum_predicted_outer_region_face_violation_m': maximum_outer,
            'predicted_outer_region_face_maxima_m': outer_face_maxima.tolist(),
            'predicted_outer_region_face_order': ['+x', '+y', '+z', '-x', '-y', '-z'],
            'predicted_outer_region_outside_fraction': (outside_outer_prediction_samples/outer_prediction_samples
                                                       if outer_prediction_samples else None),
            'maximum_logged_outer_slack_m': maximum_outer_slack if outer_mode == 'soft' else None,
            'minimum_logged_outer_slack_m': minimum_outer_slack,
            'maximum_outer_face_violation_above_corresponding_slack_m': (maximum_uncovered_outer_gap
                                                                       if outer_mode == 'soft' else None),
            'minimum_predicted_center_depth_m': minimum_depth,
            'vertical_braking_guard': guard,
            'braking_constraint_mode': braking_mode,
            'minimum_predicted_vertical_braking_margin_m': minimum_braking_margin,
            'predicted_negative_vertical_braking_margin_fraction': (negative_braking_prediction_samples/braking_prediction_samples
                                                                    if braking_prediction_samples else None),
            'minimum_logged_vertical_braking_slack_m': minimum_braking_slack,
            'maximum_logged_vertical_braking_slack_m': maximum_braking_slack,
            'minimum_predicted_vertical_braking_margin_with_slack_m': minimum_braking_relaxed_margin,
            'minimum_initial_prediction_vertical_braking_margin_m': minimum_initial_braking_margin,
            'maximum_vertical_braking_minimum_log_discrepancy_m': maximum_braking_log_error,
            'maximum_fov_gap_above_logged_horizon_slack': maximum_soft_face_gap,
            'maximum_region_gap_above_logged_horizon_slack_m': maximum_region_gap,
            'scope': 'Center depth remains hard. Outer bounds are checked directly in hard mode, or against every recorded nonnegative face/stage slack in soft mode. An enabled empirical vertical reserve is checked at predicted stages 1 through N using world altitude, directly in hard mode or against its own nonnegative stage slack in soft mode; initial prediction states are diagnostic only. Other soft checks use horizon maximum slacks, a necessary consistency check rather than a full NLP reconstruction. Actual outer-region and vertical-reserve metrics remain independently recomputed observations.'}


def check_inner_loop_evidence(name, arrays, logs, cfg, check):
    """Check new feedback memory and saved future inputs without model helpers."""
    steps, horizon = len(arrays['inputs']), cfg['horizon']
    shapes = {'angular_velocity_body_rad_s': (steps+1, 3), 'yaw_reference_rad': (steps+1,),
              'control_predictions': (steps, 4, horizon), 'drone_predictions': (steps, 13, horizon+1)}
    valid = True
    for key, shape in shapes.items():
        correct = key in arrays and arrays[key].shape == shape
        check.require(correct, f'{name}: unexpected inner-loop {key} shape')
        valid = valid and correct
        if correct:
            finite = bool(np.all(np.isfinite(arrays[key])))
            check.require(finite, f'{name}: nonfinite inner-loop {key}')
            valid = valid and finite
    if not valid:
        return {'checked': False, 'scope': 'Invalid shapes or nonfinite evidence prevented inner-loop checks.'}
    omega, yawref = arrays['angular_velocity_body_rad_s'], arrays['yaw_reference_rad']
    controls, prediction = arrays['control_predictions'], arrays['drone_predictions']
    tol, dt = cfg['constraint_tolerance'], cfg['dt']
    check.close(omega[0], np.zeros(3), f'{name}: initial body omega must match plant initialization')
    check.close(yawref[0], cfg['initial_state'][6], f'{name}: initial yaw reference must match plant initialization')
    check.close(prediction[:, 9:12, 0], omega[:-1], f'{name}: NLP initial body omega disagrees with current feedback', atol=tol)
    check.close(prediction[:, 12, 0], yawref[:-1], f'{name}: NLP initial yaw reference disagrees with current feedback', atol=tol)
    expected_yawref = yawref[0]+np.r_[0., dt*np.cumsum(arrays['inputs'][:, 3])]
    check.close(yawref, expected_yawref, f'{name}: actual yaw reference command integration', atol=1e-9)
    check.close(controls[:, :, 0], arrays['inputs'], f'{name}: first predicted input disagrees with applied input', atol=1e-9)
    yawref_residual = np.diff(prediction[:, 12, :], axis=1)-dt*controls[:, 3, :]
    check.close(yawref_residual, np.zeros((steps, horizon)), f'{name}: predicted yaw reference stage integration', atol=tol)
    check.require(np.all(np.abs(controls[:, :3]) <= 6.+tol), f'{name}: future acceleration command bound')
    check.require(np.all(np.abs(controls[:, 3]) <= 2.+tol), f'{name}: future yaw-rate command bound')
    tilt = np.deg2rad(cfg['tracking_mpc']['max_tilt_deg'])
    force_cone_gap = np.sum(controls[:, :2]**2, axis=1)-((9.81+controls[:, 2])*np.tan(tilt))**2
    force_squared = np.sum((controls[:, :3]+np.array([0., 0., 9.81])[None, :, None])**2, axis=1)
    check.require(np.all(force_cone_gap <= tol), f'{name}: future force-cone constraint')
    check.require(np.all(force_squared <= 25.**2+tol), f'{name}: future thrust-norm constraint')
    for k in range(steps):
        row = logs[k]
        # row[k].plant is the state after applying action k. Feeding it back
        # into prediction[k,:,0] would leak one future simulated observation.
        check.close(omega[k+1], row['plant']['angular_velocity_body_rad_s'], f'{name}: post-action body omega log at {k}')
        check.close(yawref[k+1], row['plant']['yaw_reference_rad'], f'{name}: post-action yaw reference log at {k}')
        saved_inputs = np.asarray(row['solver'].get('prediction_inputs'), dtype=float)
        check.close(saved_inputs, controls[k], f'{name}: full prediction input log at {k}', atol=1e-9)
    return {'checked': True,
            'maximum_initial_body_omega_discrepancy_rad_s': (float(np.max(np.abs(prediction[:, 9:12, 0]-omega[:-1]))) if steps else None),
            'maximum_initial_yaw_reference_discrepancy_rad': (float(np.max(np.abs(prediction[:, 12, 0]-yawref[:-1]))) if steps else None),
            'maximum_actual_yaw_reference_integral_discrepancy_rad': float(np.max(np.abs(yawref-expected_yawref))),
            'maximum_predicted_yaw_reference_integration_residual_rad': (float(np.max(np.abs(yawref_residual))) if steps else None),
            'maximum_future_force_cone_residual': (float(np.max(force_cone_gap)) if steps else None),
            'maximum_future_thrust_norm_N_for_unit_mass': (float(np.sqrt(force_squared.max())) if steps else None),
            'scope': 'Initial omega is body-frame angular velocity, not Euler angle rates. Initial yaw reference is controller memory, not actual yaw. Full future input bounds, force cone, thrust norm and yaw-reference integration are checked at every horizon stage; these do not prove the remaining nonlinear prediction dynamics.'}


def check_same_model_dynamics(name, arrays, cfg, check):
    """Re-evaluate saved NLP transitions, not independent physical validation."""
    from drone_following.inner_loop_model import make_inner_loop_step

    states, controls = arrays['drone_predictions'], arrays['control_predictions']
    steps, horizon = len(arrays['inputs']), cfg['horizon']
    correct = states.shape == (steps, 13, horizon+1) and controls.shape == (steps, 4, horizon)
    check.require(correct, f'{name}: same-model dynamics evidence shape')
    if not correct:
        return {'checked': False, 'transition_count': 0}
    count = steps*horizon
    tolerance = cfg['constraint_tolerance']
    substeps = cfg.get('tracking_mpc', {}).get('inner_loop_substeps', 5)
    smoothing = cfg.get('tracking_mpc', {}).get('inner_loop_torque_smoothing_Nm', 0.)
    scope = ('Same-model consistency only: the configured inner-loop RK4 predictor is reused to recompute '
             'each saved state/input transition. This checks saved NLP equality constraints; it does not '
             'independently validate predictor equations or prove physical model accuracy. Fresh MuJoCo '
             'applied-control reintegration is reported separately.')
    maximum, component_maxima = None, None
    if count:
        predictor = make_inner_loop_step(dt=cfg['dt'], substeps=substeps,
                                         torque_smoothing_Nm=smoothing)
        # Columns retain the (executed command, future stage) pair; neither
        # stage zero nor the first future input is shifted or dropped.
        before = states[:, :, :-1].transpose(1, 0, 2).reshape(13, count)
        after = states[:, :, 1:].transpose(1, 0, 2).reshape(13, count)
        commands = controls.transpose(1, 0, 2).reshape(4, count)
        recomputed = np.asarray(predictor.map(count)(before, commands), dtype=float)
        finite = bool(np.all(np.isfinite(recomputed)) and np.all(np.isfinite(after)))
        check.require(finite, f'{name}: nonfinite same-model dynamics recurrence')
        if finite:
            absolute = np.abs(recomputed-after)
            maximum = float(absolute.max())
            component_maxima = absolute.max(axis=1).tolist()
            check.require(maximum <= tolerance, f'{name}: same-model future dynamics residual exceeds tolerance')
    return {'checked': True, 'transition_count': count, 'prediction_substeps': substeps,
            'predictor_torque_smoothing_Nm': smoothing,
            'absolute_tolerance': tolerance, 'maximum_absolute_residual': maximum,
            'state_order': ['px_m', 'py_m', 'pz_m', 'vx_mps', 'vy_mps', 'vz_mps',
                            'yaw_rad', 'roll_rad', 'pitch_rad', 'omega_x_rad_s',
                            'omega_y_rad_s', 'omega_z_rad_s', 'yaw_reference_rad'],
            'maximum_absolute_residual_by_state_component': component_maxima, 'scope': scope}


def check_run_matrix(names, expected, check, allow_partial_matrix=False):
    if allow_partial_matrix:
        check.require(bool(names) and len(names) == len(set(names)) and set(names) <= expected,
                      'Recorded run subset is empty, duplicated or outside the configured matrix')
    else:
        check.require(len(names) == len(expected) and set(names) == expected, 'Run matrix incomplete or duplicated')
    return {'matrix_complete': len(names) == len(expected) and set(names) == expected,
            'partial_matrix_requested': allow_partial_matrix,
            'unrecorded_runs': sorted(expected-set(names))}


def audit_directory(directory, allow_partial_matrix=False, interruption_manifest=None):
    check = base.Check()
    manifest_path = directory/'summary.json'
    initial_manifest = manifest_path.read_bytes()
    manifest = json.loads(initial_manifest)
    cfg, results = manifest['config'], manifest['results']
    interruption_bytes = interruption_manifest.read_bytes() if interruption_manifest else None
    annotations = ([] if interruption_bytes is None else
                   [row for row in json.loads(interruption_bytes)['records'] if row['route'] == directory.name])
    annotation_by_name = {row['diagnostics']: row for row in annotations}
    check.require(len(annotation_by_name) == len(annotations), 'Duplicate termination annotations')
    expected = {'--'.join(parts) for parts in itertools.product(cfg['controllers'], cfg['plants'], cfg['information_modes'])}
    names = [base.name_for(r) for r in results]
    check.require(set(cfg['controllers']) <= CONTROLLERS, 'Unexpected framing controller')
    check.require(cfg['plants'] == ['mujoco_rigid_body'], 'Framing reintegration audit expects the MuJoCo plant only')
    matrix = check_run_matrix(names, expected, check, allow_partial_matrix)
    check.require(np.isfinite(cfg['dt']) and cfg['dt'] > 0, 'Invalid sampling interval')
    check.close(round(cfg['duration_s']/cfg['dt'])*cfg['dt'], cfg['duration_s'], 'Duration is not on sample grid')
    hashes = base.source_audit(manifest, check)
    inner_loop = cfg.get('tracking_mpc', {}).get('prediction_model') == 'inner_loop'
    verified, cached = [], {}
    for result in results:
        name = base.name_for(result)
        try:
            record, arrays = base.audit_run(directory, result, cfg, check,
                                            expected_prediction_dim=13 if inner_loop else None)
            logs = json.loads((directory/f'{name}-diagnostics.json').read_text())
            if interruption_manifest is not None and not result['completed']:
                annotation = annotation_by_name.get(f'{name}-diagnostics.json')
                check.require(annotation is not None, f'{name}: missing supplied termination annotation')
                if annotation is not None:
                    check.require(annotation['executed_steps'] == record['executed_steps'], f'{name}: annotated executed count differs')
                    check.require(annotation['last_status'] == record['failure_return_status'], f'{name}: annotated solver status differs')
                    valid_classification = ((annotation['classification'] == 'administrative_interrupt' and
                                             annotation['experimental_failure_evidence'] is False) or
                                            (annotation['classification'] == 'natural_iteration_limit' and
                                             annotation['experimental_failure_evidence'] is True))
                    check.require(valid_classification, f'{name}: inconsistent termination annotation')
                    record['termination_annotation'] = annotation
            record['framing'] = compare_framing(name, result, arrays, cfg, check)
            record['predicted_constraints'] = check_predicted_constraints(name, arrays, logs, cfg, check)
            if inner_loop:
                record['inner_loop_evidence'] = check_inner_loop_evidence(name, arrays, logs, cfg, check)
                record['same_model_dynamics_consistency'] = check_same_model_dynamics(name, arrays, cfg, check)
            base.SELECTED = name  # Label errors correctly; changes no solver/plant behavior.
            record['reintegration'] = base.reintegrate(result, arrays, cfg, check)
            verified.append(record); cached[name] = arrays
        except (OSError, KeyError, ValueError, IndexError, TypeError) as error:
            check.require(False, f'{name}: {type(error).__name__}: {error}')
    communication = base.audit_communication(directory, manifest, cfg, check)
    comparisons = []
    for mode in cfg['information_modes']:
        names = [f'{c}--mujoco_rigid_body--{mode}' for c in cfg['controllers']]
        if not all(n in cached for n in names):
            continue
        prefix = min(len(cached[n]['inputs']) for n in names)
        common = {}
        for name in names:
            sample_arrays = {k: v[:prefix+1] for k, v in cached[name].items()
                             if k in ('drone', 'car', 'quaternion_wxyz')}
            metrics, _, _ = independent_framing(sample_arrays, cfg)
            common[name] = metrics
        comparisons.append({'information_mode': mode, 'common_prefix_steps': prefix,
                            'common_prefix_duration_s': prefix*cfg['dt'], 'metrics': common})
    final_hashes = base.source_audit(manifest, check)
    check.require(final_hashes == hashes, 'Numerical source changed during audit')
    check.require(manifest_path.read_bytes() == initial_manifest, 'Study manifest changed during audit')
    if interruption_manifest is not None:
        check.require(interruption_manifest.read_bytes() == interruption_bytes, 'Termination annotations changed during audit')
    return {'directory': str(directory), 'passed_data_integrity': not check.errors,
            'checks': check.count, 'errors': check.errors,
            **matrix,
            'requested_runs': len(expected), 'recorded_runs': len(results),
            'full_runs': sum(r['completed'] for r in results),
            'partial_runs': [base.name_for(r) for r in results if not r['completed']],
            'reintegrated_control_steps': sum(r['reintegration']['executed_steps'] for r in verified),
            'source_hashes': hashes, 'runs': verified,
            'termination_annotation_source': (None if interruption_bytes is None else
                                             {'path': str(interruption_manifest), 'sha256': hashlib.sha256(interruption_bytes).hexdigest(),
                                              'scope': 'Externally supplied administrative-stop classification, checked against recorded step counts and solver statuses; not inferred from solver status alone.'}),
            'full_route_communication': communication, 'common_prefix_comparisons': comparisons}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', type=Path, nargs='+')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--allow-partial-matrix', action='store_true',
                        help='Audit only currently recorded runs while explicitly reporting unrecorded conditions')
    parser.add_argument('--interruption-manifest', type=Path,
                        help='Attach supplied administrative-stop classifications and check them against saved records')
    args = parser.parse_args()
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    output = args.output or args.directories[0].parent/f'framing-audit-{stamp}.json'
    if output.exists():
        parser.error('Choose a new audit output path to preserve prior evidence')
    records = [audit_directory(directory, args.allow_partial_matrix, args.interruption_manifest) for directory in args.directories]
    report = {'kind': 'Independent numerical framing-data audit and fresh applied-control MuJoCo reintegration',
              'timestamp_utc': datetime.now(timezone.utc).isoformat(),
              'audit_source_sha256': {f'tools/{p.name}': hashlib.sha256(p.read_bytes()).hexdigest()
                                      for p in (Path(__file__), Path(base.__file__))},
              'passed_data_integrity': all(r['passed_data_integrity'] for r in records),
              'checks': sum(r['checks'] for r in records),
              'reintegrated_control_steps': sum(r['reintegrated_control_steps'] for r in records),
              'groups': records,
              'limitations': ['Data integrity does not turn a stopped run into a complete success.',
                              'An explicitly allowed partial matrix audits only recorded cases; unrecorded conditions remain listed and are not counted as successful runs.',
                              'Administrative interruptions are not experimental solver/feasibility failures; supplied stop annotations retain this distinction.',
                              'Actual sampled outer-region or FOV violations remain observations; prediction bounds do not certify plant safety.',
                              'An enabled vertical braking guard is an empirical reserve using a design deceleration, not certified braking authority or a recovery guarantee.',
                              'Soft outer and braking constraints use their full recorded stage slacks; FOV/depth/separation/preferred-region checks use horizon maxima. Full future inputs are checked only for inner-loop runs that save them.',
                              'Area is a local Jacobian ellipse approximation, not an exact silhouette or sensor measurement.',
                              'Inner-loop future dynamics recurrence reuses the same predictor to check saved constraints; this is not independent physical model validation.',
                              'No optimizer, hardware, graphics or real-time deadline execution is rerun.']}
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    for record in records:
        print(f"{record['directory']}: {'PASS' if record['passed_data_integrity'] else 'FAIL'}; "
              f"{record['recorded_runs']}/{record['requested_runs']} recorded, "
              f"{record['full_runs']}/{record['requested_runs']} complete; {record['checks']} checks; "
              f"{len(record['errors'])} errors", flush=True)
        for error in record['errors']:
            print('  '+error)
    print(f'Saved: {output}', flush=True)
    return 0 if report['passed_data_integrity'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
