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
    maximum_outer, minimum_depth, maximum_soft_face_gap, maximum_region_gap = 0., None, 0., 0.
    maximum_outer_slack, maximum_uncovered_outer_gap = 0., 0.
    minimum_outer_slack = None
    outer_face_maxima = np.zeros(6)
    outer_prediction_samples, outside_outer_prediction_samples = 0, 0
    for k, (prediction, car_prediction) in enumerate(zip(arrays['drone_predictions'], arrays['car_predictions'])):
        check.close(prediction[7:9, 0], arrays['euler_rpy_rad'][k, :2], f'{name}: initial predicted roll/pitch {k}', atol=tol)
        solver = logs[k]['solver']
        check.require(solver['following_objective'] == ('fixed' if name.startswith('framing_fixed--') else 'region'), f'{name}: wrong objective label at {k}')
        check.require(solver['image_area_weight'] == (1. if name.startswith('framing_region_area--') else 0.), f'{name}: wrong area weight at {k}')
        check.require(solver['visibility_target'] == 'box', f'{name}: wrong visibility target at {k}')
        check.require(solver.get('outer_constraint_mode', 'hard') == outer_mode,
                      f'{name}: outer constraint mode disagrees at {k}')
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
            'maximum_fov_gap_above_logged_horizon_slack': maximum_soft_face_gap,
            'maximum_region_gap_above_logged_horizon_slack_m': maximum_region_gap,
            'scope': 'Center depth remains hard. Outer bounds are checked directly in hard mode, or against every recorded nonnegative face/stage slack in soft mode. Other soft checks use horizon maximum slacks, a necessary consistency check rather than a full NLP reconstruction. Actual outer-region metrics remain independently recomputed observations.'}


def audit_directory(directory):
    check = base.Check()
    manifest_path = directory/'summary.json'
    initial_manifest = manifest_path.read_bytes()
    manifest = json.loads(initial_manifest)
    cfg, results = manifest['config'], manifest['results']
    expected = {'--'.join(parts) for parts in itertools.product(cfg['controllers'], cfg['plants'], cfg['information_modes'])}
    names = [base.name_for(r) for r in results]
    check.require(set(cfg['controllers']) <= CONTROLLERS, 'Unexpected framing controller')
    check.require(cfg['plants'] == ['mujoco_rigid_body'], 'Framing reintegration audit expects the MuJoCo plant only')
    check.require(len(names) == len(expected) and set(names) == expected, 'Run matrix incomplete or duplicated')
    check.require(np.isfinite(cfg['dt']) and cfg['dt'] > 0, 'Invalid sampling interval')
    check.close(round(cfg['duration_s']/cfg['dt'])*cfg['dt'], cfg['duration_s'], 'Duration is not on sample grid')
    hashes = base.source_audit(manifest, check)
    verified, cached = [], {}
    for result in results:
        name = base.name_for(result)
        try:
            record, arrays = base.audit_run(directory, result, cfg, check)
            logs = json.loads((directory/f'{name}-diagnostics.json').read_text())
            record['framing'] = compare_framing(name, result, arrays, cfg, check)
            record['predicted_constraints'] = check_predicted_constraints(name, arrays, logs, cfg, check)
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
    return {'directory': str(directory), 'passed_data_integrity': not check.errors,
            'checks': check.count, 'errors': check.errors,
            'requested_runs': len(expected), 'recorded_runs': len(results),
            'full_runs': sum(r['completed'] for r in results),
            'partial_runs': [base.name_for(r) for r in results if not r['completed']],
            'reintegrated_control_steps': sum(r['reintegration']['executed_steps'] for r in verified),
            'source_hashes': hashes, 'runs': verified,
            'full_route_communication': communication, 'common_prefix_comparisons': comparisons}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', type=Path, nargs='+')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    output = args.output or args.directories[0].parent/f'framing-audit-{stamp}.json'
    if output.exists():
        parser.error('Choose a new audit output path to preserve prior evidence')
    records = [audit_directory(directory) for directory in args.directories]
    report = {'kind': 'Independent numerical framing-data audit and fresh applied-control MuJoCo reintegration',
              'timestamp_utc': datetime.now(timezone.utc).isoformat(),
              'audit_source_sha256': {f'tools/{p.name}': hashlib.sha256(p.read_bytes()).hexdigest()
                                      for p in (Path(__file__), Path(base.__file__))},
              'passed_data_integrity': all(r['passed_data_integrity'] for r in records),
              'checks': sum(r['checks'] for r in records),
              'reintegrated_control_steps': sum(r['reintegrated_control_steps'] for r in records),
              'groups': records,
              'limitations': ['Data integrity does not turn a stopped run into a complete success.',
                              'Actual sampled outer-region or FOV violations remain observations; prediction bounds do not certify plant safety.',
                              'Soft outer constraints use full recorded face/stage slacks; FOV/depth/separation/preferred-region checks use horizon maxima. Full future inputs were not saved.',
                              'Area is a local Jacobian ellipse approximation, not an exact silhouette or sensor measurement.',
                              'No optimizer, hardware, graphics or real-time deadline execution is rerun.']}
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    for record in records:
        print(f"{record['directory']}: {'PASS' if record['passed_data_integrity'] else 'FAIL'}; "
              f"{record['full_runs']}/{record['requested_runs']} complete; {record['checks']} checks; "
              f"{len(record['errors'])} errors", flush=True)
        for error in record['errors']:
            print('  '+error)
    print(f'Saved: {output}', flush=True)
    return 0 if report['passed_data_integrity'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
