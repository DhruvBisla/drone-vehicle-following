"""Compare causal communication and a force-driven MuJoCo plant.

The team baseline is unchanged. Perfect lookahead alone can read future truth.
All other predictors receive one current CarState at each step. Failed solves
stop only their run and are retained in the report; there is no debug fallback.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import subprocess

import numpy as np
from drone_following.communication import V2VChannel
from drone_following.controller import MPCController, SolveFailure
from drone_following.dynamics import step
from drone_following.mujoco_plant import MuJoCoPlant
from drone_following.state import CarState, DroneState
from drone_following.scenarios import car_trajectory
from drone_following.target_geometry import car_box_corners

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR', str(ROOT / '.cache/matplotlib'))
os.environ.setdefault('XDG_CACHE_HOME', str(ROOT / '.cache'))
os.environ['MPLBACKEND'] = 'Agg'

GEOMETRY_KEYS = ('d_ref', 'd_min', 'cam_tilt_deg', 'fov_h_deg', 'fov_v_deg', 'fov_margin')
FRAMING_CONTROLLERS = ('framing_fixed', 'framing_region', 'framing_region_area')
TRACKING_CONTROLLERS = ('camera_tracking', 'camera_tracking_no_attitude', 'camera_tracking_box', *FRAMING_CONTROLLERS)


def validate_config(cfg):
    choices = {
        'plants': {'double_integrator', 'mujoco_rigid_body'},
        'controllers': {'team_baseline', *TRACKING_CONTROLLERS},
        'information_modes': {'current_state_cv', 'delayed_state_cv', 'shared_ctrv', 'perfect_lookahead'},
    }
    for key, allowed in choices.items():
        values = cfg[key]
        if not isinstance(values, list) or not values or len(values) != len(set(values)) or set(values)-allowed:
            raise ValueError(f'Invalid or duplicate {key}: {values}')
    if not isinstance(cfg['horizon'], int) or cfg['horizon'] < 2: raise ValueError('Horizon must be an integer >= 2')
    for key in GEOMETRY_KEYS:
        if key in cfg.get('tracking_mpc', {}) and cfg['tracking_mpc'][key] != cfg['mpc'][key]:
            raise ValueError(f'Shared geometry {key} must match across controllers, plant and evaluation')
    if 'visibility_target' in cfg.get('tracking_mpc', {}):
        raise ValueError('Choose visibility_target through the controller name for a matched comparison')
    model = cfg.get('tracking_mpc', {}).get('prediction_model', 'attitude_lag')
    if model not in ('attitude_lag', 'double_integrator', 'inner_loop'):
        raise ValueError('Unknown prediction model')
    if model == 'inner_loop':
        if cfg['plants'] != ['mujoco_rigid_body'] or 'camera_tracking_no_attitude' in cfg['controllers']:
            raise ValueError('Inner-loop feedback requires the MuJoCo plant and an attitude-aware controller')
        substeps = cfg['tracking_mpc'].get('inner_loop_substeps', 5)
        if not isinstance(substeps, int) or isinstance(substeps, bool) or not 1 <= substeps <= 50:
            raise ValueError('Inner-loop substeps must be an integer in [1,50]')
    if set(cfg['controllers']) & set(FRAMING_CONTROLLERS):
        if not set(cfg['controllers']) <= set(FRAMING_CONTROLLERS):
            raise ValueError('Keep the framing study separate from legacy controller comparisons')
        required = {'following_region', 'target_height_m', 'min_center_depth_m'}
        optional = {'outer_constraint_mode', 'outer_slack_weight', 'vertical_braking_guard',
                    'braking_constraint_mode', 'braking_slack_weight'}
        framing_keys = set(cfg.get('framing_mpc', {}))
        if not required <= framing_keys or framing_keys-(required | optional):
            raise ValueError('Framing study requires common region, target height and center depth')
        if 'image_area' in cfg.get('tracking_mpc', {}).get('weights', {}):
            raise ValueError('Framing controller name selects the image_area weight (0 or 1)')
        if set(cfg.get('tracking_mpc', {})) & (required | optional | {'following_objective'}):
            raise ValueError('Framing settings belong in framing_mpc')
        from drone_following.framing import validate_region
        validate_region(cfg['framing_mpc']['following_region'])
        if cfg['framing_mpc']['target_height_m'] != .75:
            raise ValueError('Framing target must be the center of the fixed 1.5 m high car')
        depth = cfg['framing_mpc']['min_center_depth_m']
        if not np.isfinite(depth) or depth <= 0:
            raise ValueError('Framing center depth must be positive and finite')
        if cfg['framing_mpc'].get('outer_constraint_mode', 'hard') not in ('hard', 'soft'):
            raise ValueError('Outer constraint mode must be hard or soft')
        weight = cfg['framing_mpc'].get('outer_slack_weight', 1000.)
        if not np.isfinite(weight) or weight <= 0:
            raise ValueError('Outer slack weight must be positive and finite')
        from drone_following.framing import validate_braking_guard
        guard = validate_braking_guard(cfg['framing_mpc'].get('vertical_braking_guard'))
        mode = cfg['framing_mpc'].get('braking_constraint_mode', 'hard')
        if mode not in ('hard', 'soft') or (mode == 'soft' and guard is None):
            raise ValueError('Braking constraint mode must be hard, or soft with a guard')
        weight = cfg['framing_mpc'].get('braking_slack_weight', 1000.)
        if not np.isfinite(weight) or weight <= 0:
            raise ValueError('Braking slack weight must be positive and finite')


def information_prediction(mode, n, dt, communication):
    if mode == 'current_state_cv': return V2VChannel('state_cv', n, dt)
    if mode in ('delayed_state_cv', 'shared_ctrv'):
        return V2VChannel('state_cv' if mode == 'delayed_state_cv' else 'shared_ctrv', n, dt, **communication)
    if mode == 'perfect_lookahead': return None
    raise ValueError(f'Unknown information mode: {mode}')


def evaluate_communication(cfg, car, out):
    """Full-duration prediction evaluation independent of controller failures."""
    n, dt = cfg['horizon'], cfg['dt']; num = round(cfg['duration_s']/dt)
    report = []
    for mode in cfg['information_modes']:
        channel = information_prediction(mode, n, dt, cfg['communication'])
        predictions, logs = [], []
        for k in range(num):
            if channel:
                pred, diag = channel.predict(k, CarState(k*dt, car[k, :3], car[k, 3:6], car[k, 6]))
                predictions.append(np.array([state_vector(s) for s in pred]))
            else:
                predictions.append(car[k:k+n+1]); diag = {'age_s': 0., 'oracle': True}
            logs.append(diag)
        predictions = np.asarray(predictions)
        truth = np.asarray([car[k:k+n+1] for k in range(num)])
        error = np.linalg.norm(predictions[:, :, :3]-truth[:, :, :3], axis=2)
        record = {'information_mode': mode, 'evaluated_source_steps': num, 'duration_s': num*dt,
                  'position_rmse_m_all_horizons': finite_rms(error), 'terminal_position_rmse_m': finite_rms(error[:, -1]),
                  'packet_age_mean_s': float(np.mean([x['age_s'] for x in logs])), 'packet_age_max_s': max(x['age_s'] for x in logs),
                  'final_channel_diagnostics': logs[-1],
                  'scope': 'Full common route and horizon, independent of controller completion; oracle is not a communication implementation.'}
        report.append(record)
        np.savez_compressed(out/f'communication--{mode}.npz', predictions=predictions, truth=truth,
                            packet_age_s=np.array([x['age_s'] for x in logs]))
    (out/'communication-summary.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    return report


def state_vector(state):
    return np.r_[state.position, state.velocity, state.yaw]


def yaw_camera(drone, point, tilt_deg):
    dp = point - drone[:3]
    c, s = np.cos(drone[6]), np.sin(drone[6])
    xb, yb, zb = c*dp[0]+s*dp[1], -s*dp[0]+c*dp[1], dp[2]
    ct, st = np.cos(np.deg2rad(tilt_deg)), np.sin(np.deg2rad(tilt_deg))
    optical = np.array([-yb, -(st*xb+ct*zb), ct*xb-st*zb])
    return (optical[:2]/optical[2] if optical[2] > 1e-6 else np.full(2, np.nan), float(optical[2]))


def finite_rms(values):
    values = np.asarray(values)
    return float(np.sqrt(np.mean(values**2))) if values.size else None


def evaluate(arrays, logs, cfg, requested_steps):
    x, car = arrays['drone'], arrays['car']
    uv, depth = arrays['image_uv'], arrays['optical_depth']
    valid = depth > 1e-6
    limits = np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'], cfg['mpc']['fov_v_deg']])/2)
    visible = valid & np.all(np.abs(uv) <= limits, axis=1)
    dist = np.linalg.norm(x[:, :3]-car[:, :3], axis=1)
    heading_error = np.arctan2(np.sin(x[:, 6]-car[:, 6]), np.cos(x[:, 6]-car[:, 6]))
    times = np.array([row['solver']['solve_ms'] for row in logs])
    ages = np.array([row['communication']['age_s'] for row in logs])
    inputs = arrays['inputs']
    executed = len(inputs)
    both_visible = valid & np.all(np.isfinite(arrays['yaw_only_image_uv']), axis=1)
    prediction_error = arrays['car_predictions'][:, :, :3]-arrays['future_car_truth'][:, :, :3]
    horizontal = cfg['mpc']['d_ref']*np.cos(np.deg2rad(cfg['mpc']['cam_tilt_deg']))
    height = cfg['mpc']['d_ref']*np.sin(np.deg2rad(cfg['mpc']['cam_tilt_deg']))
    reference = car[:, :3]+np.column_stack([-horizontal*np.cos(car[:, 6]), -horizontal*np.sin(car[:, 6]), np.full(len(car), height)])
    corners_visible = (arrays['car_corner_depth'] > 1e-6) & np.all(np.abs(arrays['car_corner_uv']) <= limits, axis=2)
    box_positive_depth = np.all(arrays['car_corner_depth'] > 1e-6, axis=1)
    box_uv = arrays['car_corner_uv'][box_positive_depth]
    # Unclipped projected bounding rectangle; this is not silhouette area or
    # detector confidence. Values can exceed one when the car fills the frame.
    box_area = np.prod(np.ptp(box_uv, axis=1)/(2*limits), axis=1)
    box_margin = 1.-np.max(np.abs(box_uv)/limits, axis=(1, 2))
    return {
        'completed': executed == requested_steps,
        'requested_steps': requested_steps, 'executed_steps': executed,
        'evaluated_duration_s': executed*cfg['dt'],
        'accepted_solves': sum(row['solver']['accepted'] for row in logs),
        'failed_solves': sum(not row['solver']['accepted'] for row in logs),
        'standoff_rmse_m': finite_rms(dist-cfg['mpc']['d_ref']),
        'following_offset_rmse_m': finite_rms(np.linalg.norm(x[:, :3]-reference, axis=1)),
        'minimum_distance_m': float(dist.min()),
        'distance_violation_fraction': float(np.mean(dist < cfg['mpc']['d_min']-1e-5)),
        'minimum_altitude_m': float(x[:, 2].min()),
        'altitude_violation_fraction': float(np.mean(x[:, 2] < 2.-1e-5)),
        'max_realized_speed_mps': float(np.linalg.norm(x[:, 3:6], axis=1).max()),
        'speed_above_candidate_limit_fraction': float(np.mean(np.linalg.norm(x[:, 3:6], axis=1) > cfg.get('tracking_mpc', {}).get('max_speed_mps', 15.)+1e-5)),
        'out_of_physical_fov_fraction': float(np.mean(~visible)),
        'car_box_out_of_physical_fov_fraction': float(np.mean(~np.all(corners_visible, axis=1))),
        'car_box_projected_bbox_area_fraction_mean_valid_depth_only': float(np.mean(box_area)) if len(box_area) else None,
        'car_box_min_fov_margin_valid_depth_only': float(np.min(box_margin)) if len(box_margin) else None,
        'car_box_positive_depth_fraction': float(np.mean(box_positive_depth)),
        'invalid_depth_fraction': float(np.mean(~valid)),
        'image_center_rms_normalized_valid_depth_only': finite_rms(np.linalg.norm(uv[valid], axis=1)),
        'yaw_only_camera_disagreement_rms_normalized': finite_rms(np.linalg.norm(uv[both_visible]-arrays['yaw_only_image_uv'][both_visible], axis=1)),
        'heading_error_rms_rad': finite_rms(heading_error),
        'roll_pitch_rms_rad': finite_rms(np.linalg.norm(arrays['euler_rpy_rad'][:, :2], axis=1)),
        'max_abs_roll_pitch_rad': float(np.abs(arrays['euler_rpy_rad'][:, :2]).max()),
        'prediction_position_rmse_m_all_horizons': finite_rms(np.linalg.norm(prediction_error, axis=2)),
        'prediction_terminal_position_rmse_m': finite_rms(np.linalg.norm(prediction_error[:, -1], axis=1)) if executed else None,
        'packet_age_mean_s': float(ages.mean()) if len(ages) else None,
        'packet_age_max_s': float(ages.max()) if len(ages) else None,
        'solve_ms_median': float(np.median(times)) if len(times) else None,
        'solve_ms_p95': float(np.percentile(times, 95)) if len(times) else None,
        'solve_ms_max': float(times.max()) if len(times) else None,
        'solve_deadline_exceedance_fraction': float(np.mean(times > 1000*cfg['dt'])) if len(times) else None,
        'command_jerk_rms_mps3': finite_rms(np.linalg.norm(np.diff(inputs[:, :3], axis=0)/cfg['dt'], axis=1)),
        'metric_scope': 'All realized state samples including initialization; point and car-box FOV use actual attitude and ignore occlusion. Car box is 4x1.8x1.5 m. Partial runs are not full successes. Timing is solve+validation only.'
    }


def run(controller_name, plant_name, information_mode, cfg, car):
    if plant_name not in ('mujoco_rigid_body', 'double_integrator'): raise ValueError(f'Unknown plant: {plant_name}')
    dt, n = cfg['dt'], cfg['horizon']
    num = round(cfg['duration_s']/dt)
    x = np.asarray(cfg['initial_state'], dtype=float)
    drone = DroneState(x[:3], x[3:6], x[6])
    plant = MuJoCoPlant(drone, dt, camera_tilt_deg=cfg['mpc']['cam_tilt_deg']) if plant_name == 'mujoco_rigid_body' else None
    if controller_name == 'team_baseline':
        controller = MPCController(n, dt, cfg['constraint_tolerance'], **cfg['mpc'])
    elif controller_name in TRACKING_CONTROLLERS:
        from drone_following.tracking_mpc import TrackingMPCController
        settings = {key: cfg['mpc'][key] for key in GEOMETRY_KEYS}
        settings.update(cfg.get('tracking_mpc', {}))
        settings['visibility_target'] = 'box' if controller_name == 'camera_tracking_box' or controller_name in FRAMING_CONTROLLERS else 'point'
        if controller_name in FRAMING_CONTROLLERS:
            settings.update(cfg['framing_mpc'])
            settings['following_objective'] = 'fixed' if controller_name == 'framing_fixed' else 'region'
            settings['weights'] = dict(settings.get('weights', {}), image_area=1. if controller_name == 'framing_region_area' else 0.)
        if controller_name == 'camera_tracking_no_attitude':
            settings['prediction_model'] = 'double_integrator'
        controller = TrackingMPCController(n, dt, cfg['constraint_tolerance'], **settings)
    else:
        raise ValueError(f'Unknown controller: {controller_name}')
    channel = information_prediction(information_mode, n, dt, cfg['communication'])
    history, uv_log, depth_log, yaw_uv_log, quaternion_log, attitude_log = [], [], [], [], [], []
    inputs, logs, predictions, drone_predictions, future_truth = [], [], [], [], []
    corner_uv_log, corner_depth_log = [], []
    uses_inner_loop = controller_name in TRACKING_CONTROLLERS and controller.prediction_model == 'inner_loop'
    angular_velocity_log, yaw_reference_log, control_predictions = [], [], []

    def record(k):
        state = state_vector(drone)
        yaw_uv, yaw_depth = yaw_camera(state, car[k, :3], cfg['mpc']['cam_tilt_deg'])
        if plant:
            plant.set_car(CarState(k*dt, car[k, :3], car[k, 3:6], car[k, 6]))
            uv, depth = plant.camera_coordinates(car[k, :3])
            diag = plant.diagnostics()
            quat, attitude = diag['quaternion_wxyz'], diag['euler_rpy_rad']
            if uses_inner_loop:
                angular_velocity_log.append(diag['angular_velocity_body_rad_s'])
                yaw_reference_log.append(diag['yaw_reference_rad'])
        else:
            uv, depth = yaw_uv, yaw_depth
            quat, attitude = [np.cos(drone.yaw/2), 0, 0, np.sin(drone.yaw/2)], [0, 0, drone.yaw]
        history.append(state); uv_log.append(uv); depth_log.append(depth)
        yaw_uv_log.append(yaw_uv); quaternion_log.append(quat); attitude_log.append(attitude)
        corners = car_box_corners(car[k, :3], car[k, 6])
        projection = [plant.camera_coordinates(p) if plant else yaw_camera(state, p, cfg['mpc']['cam_tilt_deg']) for p in corners]
        corner_uv_log.append([u for u, d in projection]); corner_depth_log.append([d for u, d in projection])

    record(0)
    for k in range(num):
        current = CarState(k*dt, car[k, :3], car[k, 3:6], car[k, 6])
        if channel:
            prediction, communication = channel.predict(k, current)
        else:
            prediction = tuple(CarState((k+j)*dt, row[:3], row[3:6], row[6]) for j, row in enumerate(car[k:k+n+1]))
            communication = {'age_s': 0., 'source_timestamp': k*dt, 'oracle': True}
        try:
            if controller_name in TRACKING_CONTROLLERS:
                feedback = (dict(body_angular_velocity=angular_velocity_log[-1], yaw_reference=yaw_reference_log[-1])
                            if uses_inner_loop else {})
                solution = controller.solve(drone, prediction, attitude_rpy=np.asarray(attitude_log[-1]), **feedback)
            else:
                solution = controller.solve(drone, prediction)
        except SolveFailure as failure:
            logs.append({'step': k, 'time_s': k*dt, 'communication': communication, 'solver': failure.diagnostics})
            break
        action = solution.action
        drone = plant.step(action[:3], action[3]) if plant else step(drone, action[:3], action[3], dt)
        logs.append({'step': k, 'time_s': k*dt, 'communication': communication, 'solver': solution.diagnostics,
                     'plant': plant.diagnostics() if plant else {'model': 'exact_double_integrator'}})
        inputs.append(action)
        predictions.append(np.array([np.r_[s.position, s.velocity, s.yaw] for s in prediction]))
        drone_predictions.append(solution.states)
        if uses_inner_loop:
            control_predictions.append(solution.diagnostics['prediction_inputs'])
        future_truth.append(car[k:k+n+1])
        record(k+1)
    arrays = {
        'drone': np.asarray(history), 'car': car[:len(history)],
        'inputs': np.asarray(inputs).reshape(-1, 4), 'image_uv': np.asarray(uv_log),
        'optical_depth': np.asarray(depth_log), 'yaw_only_image_uv': np.asarray(yaw_uv_log),
        'quaternion_wxyz': np.asarray(quaternion_log), 'euler_rpy_rad': np.asarray(attitude_log),
        'car_corner_uv': np.asarray(corner_uv_log), 'car_corner_depth': np.asarray(corner_depth_log),
        'car_predictions': np.asarray(predictions).reshape(-1, n+1, 7),
        'future_car_truth': np.asarray(future_truth).reshape(-1, n+1, 7),
        'drone_predictions': np.asarray(drone_predictions).reshape(-1, 7 if controller_name == 'team_baseline' else controller.nx, n+1)
    }
    if uses_inner_loop:
        arrays.update(angular_velocity_body_rad_s=np.asarray(angular_velocity_log),
                      yaw_reference_rad=np.asarray(yaw_reference_log),
                      control_predictions=np.asarray(control_predictions).reshape(-1, 4, n))
    metrics = evaluate(arrays, logs, cfg, num)
    if controller_name in FRAMING_CONTROLLERS:
        from drone_following.framing_metrics import evaluate_framing
        metrics.update(evaluate_framing(arrays, cfg))
    metrics.update(controller=controller_name, plant=plant_name, information_mode=information_mode,
                   plant_parameters_and_final_diagnostics=plant.diagnostics() if plant else {'model': 'exact_double_integrator'})
    return metrics, logs, arrays


def plot_results(results, cfg, out):
    import matplotlib.pyplot as plt
    colors = dict(zip(cfg['information_modes'], ['#2874a6', '#d97728', '#2b8a5a', '#8a56a8']))
    for controller in cfg['controllers']:
        fig, axes = plt.subplots(len(cfg['plants']), 4, figsize=(15, 3.8*len(cfg['plants'])), squeeze=False, layout='constrained')
        for row, plant in enumerate(cfg['plants']):
            subset = [(m, a) for m, _, a in results if m['controller'] == controller and m['plant'] == plant]
            car = max((a['car'] for m, a in subset), key=len)
            axes[row, 0].plot(car[:, 0], car[:, 1], 'k--', label='Car')
            for metrics, a in subset:
                mode = metrics['information_mode']; color = colors[mode]
                label = mode+('' if metrics['completed'] else ' (stopped)')
                t = np.arange(len(a['drone']))*cfg['dt']
                axes[row, 0].plot(a['drone'][:, 0], a['drone'][:, 1], color=color, label=label)
                target = a['car'][:, :3]+[0., 0., cfg['framing_mpc']['target_height_m']] if controller in FRAMING_CONTROLLERS else a['car'][:, :3]
                image = a['framing_center_uv'] if controller in FRAMING_CONTROLLERS else a['image_uv']
                axes[row, 1].plot(t, np.linalg.norm(a['drone'][:, :3]-target, axis=1), color=color)
                axes[row, 2].plot(t, np.linalg.norm(image, axis=1), color=color)
                axes[row, 3].plot(t, np.rad2deg(np.linalg.norm(a['euler_rpy_rad'][:, :2], axis=1)), color=color)
            axes[row, 0].set(title=plant, xlabel='World x [m]', ylabel='World y [m]'); axes[row, 0].axis('equal')
            axes[row, 0].legend(fontsize=7)
            axes[row, 1].axhline(cfg['mpc']['d_ref'], color='gray', ls='--')
            if controller not in FRAMING_CONTROLLERS:
                axes[row, 1].axhline(cfg['mpc']['d_min'], color='red', ls=':')
            axes[row, 1].set(title='Car-center standoff' if controller in FRAMING_CONTROLLERS else 'Ground-reference standoff', xlabel='Time [s]', ylabel='Distance [m]')
            axes[row, 2].set(title='Actual mounted camera', xlabel='Time [s]', ylabel='Normalized center error')
            axes[row, 3].set(title='Actual roll / pitch magnitude', xlabel='Time [s]', ylabel='Euler norm [deg]')
            for ax in axes[row]: ax.grid(alpha=.2)
        fig.suptitle(f"{controller}: {cfg.get('scenario', 'team_route')} (one loss seed)")
        fig.savefig(out/f'{controller}-comparison.png', dpi=170)
        fig.savefig(out/f'{controller}-comparison.pdf'); plt.close(fig)


def manifest(cfg):
    git_env = os.environ.copy(); git_env.pop('GIT_CONFIG_COUNT', None)
    try:
        revision = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, env=git_env, text=True).strip()
        dirty = bool(subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT, env=git_env, text=True).strip())
    except subprocess.CalledProcessError:
        revision, dirty = 'unavailable', True
    sources = sorted([*ROOT.glob('src/drone_following/*.py'), *ROOT.glob('models/*.xml'), ROOT/'scripts/run_tracking_experiment.py', ROOT/'uv.lock'])
    return {
        'kind': 'closed_loop_numerical_communication_and_rigid_body_experiment_not_hardware_validation',
        'timestamp_utc': datetime.now(timezone.utc).isoformat(), 'config': cfg,
        'git_commit': revision, 'working_tree_dirty': dirty,
        'source_sha256': {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
        'packages': {p: importlib.metadata.version(p) for p in ['numpy', 'casadi', 'mujoco', 'matplotlib']}
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT/'configs/tracking_experiment.json')
    parser.add_argument('--output', type=Path, default=ROOT/'outputs'/datetime.now(timezone.utc).strftime('tracking-%Y%m%dT%H%M%S%fZ'))
    parser.add_argument('--duration', type=float)
    parser.add_argument('--plant', action='append', choices=['double_integrator', 'mujoco_rigid_body'])
    parser.add_argument('--mode', action='append', choices=['current_state_cv', 'delayed_state_cv', 'shared_ctrv', 'perfect_lookahead'])
    parser.add_argument('--controller', action='append', choices=['team_baseline', *TRACKING_CONTROLLERS])
    parser.add_argument('--scenario', choices=['team_route', 'smooth_lane_change', 'straight'])
    args = parser.parse_args()
    if args.output.exists() and any(args.output.iterdir()): parser.error('Use a new or empty output directory to preserve previous experiments')
    cfg = json.loads(args.config.read_text())
    for arg, key in [(args.duration, 'duration_s'), (args.plant, 'plants'), (args.mode, 'information_modes'), (args.controller, 'controllers'), (args.scenario, 'scenario')]:
        if arg is not None: cfg[key] = arg
    try: validate_config(cfg)
    except ValueError as exc: parser.error(str(exc))
    if not np.isfinite(cfg['dt']) or cfg['dt'] <= 0 or not np.isfinite(cfg['duration_s']): parser.error('Require finite duration and positive dt')
    num = round(cfg['duration_s']/cfg['dt'])
    if num < 1 or not np.isclose(num*cfg['dt'], cfg['duration_s']): parser.error('Duration must be a positive multiple of dt')
    car = car_trajectory(num+cfg['horizon']+1, cfg['dt'], cfg.get('scenario', 'team_route'))
    out = args.output; out.mkdir(parents=True, exist_ok=True)
    report = manifest(cfg); results = []
    report['communication_evaluation'] = evaluate_communication(cfg, car, out)
    for controller in cfg['controllers']:
        for plant in cfg['plants']:
            for mode in cfg['information_modes']:
                metrics, logs, arrays = run(controller, plant, mode, cfg, car)
                results.append((metrics, logs, arrays))
                name = f'{controller}--{plant}--{mode}'
                np.savez_compressed(out/f'{name}.npz', **arrays)
                (out/f'{name}-diagnostics.json').write_text(json.dumps(logs, indent=2, allow_nan=False)+'\n')
                report['results'] = [m for m, _, _ in results]
                (out/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
                distance_metric = metrics.get('framing_center_standoff_rmse_m', metrics['standoff_rmse_m'])
                print(f"{name}: {metrics['executed_steps']}/{num} steps; standoff RMSE={distance_metric:.3f} m; box outside FOV={metrics['car_box_out_of_physical_fov_fraction']:.1%}", flush=True)
    plot_results(results, cfg, out)
    print(f'Saved: {out}', flush=True)
    return 0 if all(m['completed'] for m, _, _ in results) else 2


if __name__ == '__main__':
    raise SystemExit(main())
