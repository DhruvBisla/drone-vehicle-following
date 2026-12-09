"""Prescribed computation latency with physical zero-order hold and one job in flight."""
import argparse
from copy import deepcopy
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import shutil
import numpy as np
import run_tracking_experiment as base
from drone_following.controller import SolveFailure
from drone_following.framing_metrics import evaluate_framing
from drone_following.mujoco_plant import MuJoCoPlant
from drone_following.scenarios import car_trajectory
from run_tracking_experiment import state_vector, yaw_camera
from drone_following.state import CarState, DroneState
from drone_following.target_geometry import car_box_corners
from drone_following.tracking_mpc import TrackingMPCController

ROOT = Path(__file__).resolve().parents[1]
MODES = ('current_state_cv', 'delayed_state_cv')
DELAYS = (0, 1, 2, 3)


def simulate(cfg, mode, delay_steps, controller=None):
    if isinstance(delay_steps, bool) or not isinstance(delay_steps, int) or delay_steps < 0:
        raise ValueError('delay_steps must be a nonnegative integer')
    dt, n = cfg['dt'], cfg['horizon']
    num = round(cfg['duration_s']/dt)
    car = car_trajectory(num+n+1, dt, cfg['scenario'])
    x = np.array(cfg['initial_state'])
    drone = DroneState(x[:3], x[3:6], x[6])
    plant = MuJoCoPlant(drone, dt, camera_tilt_deg=cfg['mpc']['cam_tilt_deg'])
    settings = dict(cfg['tracking_mpc'], **cfg['framing_mpc'])
    settings.update(visibility_target='box', following_objective='region')
    settings['weights'] = dict(settings['weights'], image_area=0.)
    if controller is None:
        controller = TrackingMPCController(n, dt, cfg['constraint_tolerance'], **settings)
    channel = base.information_prediction(mode, n, dt, cfg['communication'])
    history = {k: [] for k in ['drone', 'image_uv', 'optical_depth', 'yaw_only_image_uv',
                               'quaternion_wxyz', 'euler_rpy_rad', 'car_corner_uv', 'car_corner_depth',
                               'angular_velocity_body_rad_s', 'yaw_reference_rad']}

    def record(k):
        plant.set_car(CarState(k*dt, car[k, :3], car[k, 3:6], car[k, 6]))
        diag = plant.diagnostics()
        history['drone'].append(state_vector(drone))
        uv, depth = plant.camera_coordinates(car[k, :3])
        history['image_uv'].append(uv); history['optical_depth'].append(depth)
        history['yaw_only_image_uv'].append(yaw_camera(state_vector(drone), car[k, :3], cfg['mpc']['cam_tilt_deg'])[0])
        for key in ['quaternion_wxyz', 'euler_rpy_rad', 'angular_velocity_body_rad_s', 'yaw_reference_rad']:
            history[key].append(diag[key])
        projection = [plant.camera_coordinates(p) for p in car_box_corners(car[k, :3], car[k, 6])]
        history['car_corner_uv'].append([u for u, d in projection])
        history['car_corner_depth'].append([d for u, d in projection])

    active = np.zeros(4)
    origin = -1
    pending = None
    decisions, communication_log, inputs, origins = [], [], [], []
    predictions, plans, controls, solve_steps, apply_steps = [], [], [], [], []
    state_age, message_age = [], []
    terminated = None
    record(0)
    for k in range(num):
        current = CarState(k*dt, car[k, :3], car[k, 3:6], car[k, 6])
        prediction, communication = channel.predict(k, current)
        communication_log.append(communication)
        if pending is not None and pending['ready_step'] == k:
            if not pending['solver']['accepted']:
                terminated = dict(step=k, reason='solver_rejected_when_result_available')
                break
            active = np.array(pending['action'])
            origin = pending['decision_index']
            pending['applied_step'] = k
            apply_steps.append(k)
            pending = None
        # No parallel solver jobs and no pointless job finishing after the run.
        if pending is None and k+delay_steps < num:
            feedback = plant.diagnostics()
            event = dict(decision_index=len(decisions), step=k, time_s=k*dt,
                         ready_step=k+delay_steps, applied_step=None,
                         communication=communication, feedback_state=state_vector(drone).tolist(),
                         feedback_attitude_rpy=feedback['euler_rpy_rad'],
                         feedback_body_omega=feedback['angular_velocity_body_rad_s'],
                         feedback_yaw_reference=feedback['yaw_reference_rad'])
            try:
                solution = controller.solve(drone, prediction,
                    attitude_rpy=np.array(feedback['euler_rpy_rad']),
                    body_angular_velocity=feedback['angular_velocity_body_rad_s'],
                    yaw_reference=feedback['yaw_reference_rad'])
                event.update(solver=solution.diagnostics, action=np.asarray(solution.action).tolist())
                predictions.append(np.array([state_vector(s) for s in prediction]))
                plans.append(solution.states)
                controls.append(solution.diagnostics['prediction_inputs'])
                solve_steps.append(k)
            except SolveFailure as failure:
                event.update(solver=failure.diagnostics, action=None)
            decisions.append(event)
            pending = event
            if delay_steps == 0:
                if not event['solver']['accepted']:
                    terminated = dict(step=k, reason='solver_rejected_when_result_available')
                    break
                active = np.array(event['action'])
                origin = event['decision_index']
                event['applied_step'] = k
                apply_steps.append(k)
                pending = None
        inputs.append(active.copy()); origins.append(origin)
        if origin < 0:
            state_age.append(np.nan); message_age.append(np.nan)
        else:
            event = decisions[origin]
            age = (k-event['step'])*dt
            state_age.append(age)
            message_age.append(event['communication']['age_s']+age)
        drone = plant.step(active[:3], active[3])
        record(k+1)
    arrays = {k: np.asarray(v) for k, v in history.items()}
    arrays.update(inputs=np.asarray(inputs).reshape(-1, 4), car=car[:len(inputs)+1],
                  command_origin_decision=np.asarray(origins, dtype=int),
                  active_drone_state_age_s=np.asarray(state_age), active_car_message_age_s=np.asarray(message_age),
                  solve_steps=np.asarray(solve_steps, dtype=int), apply_steps=np.asarray(apply_steps, dtype=int),
                  car_predictions=np.asarray(predictions).reshape(-1, n+1, 7),
                  drone_predictions=np.asarray(plans).reshape(-1, 13, n+1),
                  control_predictions=np.asarray(controls).reshape(-1, 4, n),
                  future_car_truth=np.asarray([car[k:k+n+1] for k in solve_steps]).reshape(-1, n+1, 7))
    metrics = base.evaluate(arrays, decisions, cfg, num)
    metrics.update(evaluate_framing(arrays, cfg))
    finite = lambda x: x[np.isfinite(x)]
    metrics.update(controller='framing_region', plant='mujoco_rigid_body', information_mode=mode,
                   prescribed_delay_steps=delay_steps, prescribed_delay_s=delay_steps*dt,
                   applied_updates=len(apply_steps), initial_hover_intervals=int(np.sum(np.array(origins)<0)),
                   active_drone_state_age_max_s=float(finite(arrays['active_drone_state_age_s']).max()) if len(apply_steps) else None,
                   active_car_message_age_max_s=float(finite(arrays['active_car_message_age_s']).max()) if len(apply_steps) else None,
                   termination=terminated, plant_parameters_and_final_diagnostics=plant.diagnostics(),
                   timing_scope='Prescribed total computation latency per decision, including any cold retry. Wall time is metadata only. One solver job in flight; old command held until ready, then next solve starts. No state/plan forward compensation. Physical trajectory arrays are per interval; prediction arrays are per accepted decision.')
    return metrics, decisions, arrays, communication_log


def prepare(output):
    output.mkdir(parents=True, exist_ok=False)
    cfg = json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text())
    cfg.update(controllers=['framing_region'], scenario='team_route', information_modes=list(MODES))
    sources = base.manifest(cfg)['source_sha256']
    sources['scripts/run_delay_study.py'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    protocol = dict(timestamp_utc=datetime.now(timezone.utc).isoformat(), config=cfg,
                    modes=list(MODES), delay_steps=list(DELAYS), conditions=8, source_sha256=sources,
                    semantics='At t_k deliver any completed job, update the command, then launch a new job if idle. A zero-delay result is applied immediately. Hold initial[0,0,0,0] until first result. Physics advances continuously in 2ms steps under the held command. Poll communication every100ms even while busy. No overlapping jobs; positive-delay updates occur every max(1,d) intervals. No new job when ready_step>=180. Rejected result stops the record when it becomes available; no failed command is applied.',
                    scope='Deterministic prescribed latency, not measured desktop runtime or hard real-time execution. Unchanged warm-start policy shifts once per solve; plans and stale observations are not compensated. Controller/cost/constraints/physical parameters remain frozen. Zero-delay runs must match the audited original matrix numerically before treating positive-delay results as evidence.')
    for f in sources:
        dest = output/'source_snapshot'/f; dest.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(ROOT/f, dest)
    (output/'protocol.json').write_text(json.dumps(protocol, indent=2)+'\n')


def execute(output, mode):
    protocol = json.loads((output/'protocol.json').read_text())
    for f, h in protocol['source_sha256'].items():
        assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest() == h
    full = 0
    for delay in protocol['delay_steps']:
        out = output/f'{mode}/delay-{delay}'; out.mkdir(parents=True, exist_ok=False)
        cfg = deepcopy(protocol['config']); cfg['information_modes'] = [mode]
        metrics, events, arrays, communication = simulate(cfg, mode, delay)
        report = base.manifest(cfg)
        report.update(results=[metrics], protocol_sha256=hashlib.sha256((output/'protocol.json').read_bytes()).hexdigest())
        np.savez_compressed(out/'trajectory.npz', **arrays)
        for name, value in [('summary', report), ('decisions', events), ('communication', communication)]:
            (out/f'{name}.json').write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')
        full += int(metrics['completed'])
        print(f'{mode}/delay-{delay}: {metrics["executed_steps"]}/180 physical intervals, {metrics["applied_updates"]} updates', flush=True)
    return 0 if full == len(DELAYS) else 2


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True, type=Path); p.add_argument('--prepare', action='store_true')
    p.add_argument('--mode', choices=MODES); a = p.parse_args()
    if a.prepare: prepare(a.output)
    elif a.mode: raise SystemExit(execute(a.output, a.mode))
    else: p.error('Choose --prepare or --mode')
