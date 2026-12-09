"""Application-time prediction, matched-cadence control and warm-start ablation."""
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
from drone_following.inner_loop_model import make_inner_loop_step

ROOT = Path(__file__).resolve().parents[1]
MODES = ('current_state_cv', 'delayed_state_cv')
DELAYS = (0, 1, 2, 3)


def shift_columns(values, steps):
    """Advance a saved guess by physical stages, repeating its last column."""
    if steps < 0: raise ValueError('Cannot shift a plan backwards')
    indices = np.minimum(np.arange(values.shape[1])+steps, values.shape[1]-1)
    return values[:, indices].copy()


def align_warm_memory(controller, stages):
    """Original solver shifts once; pre-shift by stages-1, including all slacks."""
    if stages < 1: raise ValueError('Plan origins must increase')
    extra = stages-1
    if controller.previous is not None and extra:
        controller.previous = tuple(shift_columns(v, extra) for v in controller.previous)
        for name in ['previous_region', 'previous_outer', 'previous_braking']:
            values = getattr(controller, name)
            if values is not None: setattr(controller, name, shift_columns(values, extra))
    return extra


def propagate_hold(state, action, delay_steps, substep):
    """20ms predictions from frozen submission feedback; no plant calls."""
    values = [np.asarray(state).copy()]
    for _ in range(delay_steps*5):
        values.append(np.asarray(substep(values[-1], action)).ravel())
    return np.array(values)


def simulate(cfg, mode, delay_steps, controller=None, arm='B'):
    if isinstance(delay_steps, bool) or not isinstance(delay_steps, int) or delay_steps < 0:
        raise ValueError('delay_steps must be a nonnegative integer')
    if arm not in ('B', 'C', 'D'): raise ValueError('Unknown intervention arm')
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
    channel = base.information_prediction(mode, n+delay_steps, dt, cfg['communication'])
    substep = make_inner_loop_step(dt=dt/5, substeps=1,
        torque_smoothing_Nm=cfg['tracking_mpc']['inner_loop_torque_smoothing_Nm'])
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
    previous_plan_origin = None
    plan_origins = []
    latency = 0 if arm == 'C' else delay_steps
    period = max(1, delay_steps)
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
            controller.last_action = active.copy()
            origin = pending['decision_index']
            pending['applied_step'] = k
            apply_steps.append(k)
            pending = None
        # No parallel solver jobs and no pointless job finishing after the run.
        scheduled = (k >= delay_steps and (k-delay_steps) % period == 0) if arm == 'C' else k+delay_steps < num
        if pending is None and scheduled:
            feedback = plant.diagnostics()
            actual13 = np.r_[state_vector(drone), np.array(feedback['euler_rpy_rad'])[:2],
                             feedback['angular_velocity_body_rad_s'], feedback['yaw_reference_rad']]
            waiting = propagate_hold(actual13, active, latency, substep)
            initial13 = waiting[-1] if arm == 'B' else actual13
            offset = delay_steps if arm == 'B' else 0
            plan_origin = k+offset
            car_plan = prediction[offset:offset+n+1]
            shift = None if previous_plan_origin is None else plan_origin-previous_plan_origin
            extra = 0 if shift is None else align_warm_memory(controller, shift)
            # This is the command actually committed to the actuator, never
            # the newly optimized pending command. Old A already matched this
            # at its next submission; explicit restoration makes it auditable.
            controller.last_action = active.copy()
            event = dict(decision_index=len(decisions), step=k, time_s=k*dt,
                         ready_step=k+latency, applied_step=None, plan_origin_step=plan_origin,
                         arm=arm, schedule_delay_steps=delay_steps,
                         actual_computation_delay_steps=latency,
                         held_input=active.tolist(), slew_reference_input=active.tolist(),
                         waiting_prediction_state13=waiting.tolist(),
                         waiting_prediction_times_s=(k*dt+np.arange(len(waiting))*dt/5).tolist(),
                         optimization_initial_state13=initial13.tolist(),
                         frozen_car_forecast=[state_vector(s).tolist() for s in prediction],
                         frozen_car_forecast_times_s=[s.timestamp for s in prediction],
                         car_plan_times_s=[s.timestamp for s in car_plan],
                         previous_plan_origin_step=previous_plan_origin,
                         warm_total_shift_stages=shift, warm_pre_shift_stages=extra,
                         warm_tail_policy='repeat terminal column; original solver then shifts one stage',
                         communication=communication, feedback_state=state_vector(drone).tolist(),
                         feedback_attitude_rpy=feedback['euler_rpy_rad'],
                         feedback_body_omega=feedback['angular_velocity_body_rad_s'],
                         feedback_yaw_reference=feedback['yaw_reference_rad'])
            try:
                optimization_state = DroneState(initial13[:3], initial13[3:6], initial13[6])
                solution = controller.solve(optimization_state, car_plan,
                    attitude_rpy=np.array([initial13[7], initial13[8], initial13[6]]),
                    body_angular_velocity=initial13[9:12], yaw_reference=initial13[12])
                event.update(solver=solution.diagnostics, action=np.asarray(solution.action).tolist())
                predictions.append(np.array([state_vector(s) for s in car_plan]))
                plans.append(solution.states)
                controls.append(solution.diagnostics['prediction_inputs'])
                solve_steps.append(k)
                plan_origins.append(plan_origin)
                previous_plan_origin = plan_origin
                planned_u = np.asarray(solution.diagnostics['prediction_inputs'])
                block = min(period, n)
                held_block = propagate_hold(initial13, solution.action, block, substep)
                event['planned_first_block_input_spread'] = float(np.linalg.norm(planned_u[:, :block]-planned_u[:, :1], axis=0).max())
                event['held_first_block_state13'] = held_block[-1].tolist()
                event['hold_vs_plan_state13_difference'] = (held_block[-1]-solution.states[:, block]).tolist()
            except SolveFailure as failure:
                event.update(solver=failure.diagnostics, action=None)
            finally:
                controller.last_action = active.copy()
            decisions.append(event)
            pending = event
            if latency == 0:
                if not event['solver']['accepted']:
                    terminated = dict(step=k, reason='solver_rejected_when_result_available')
                    break
                active = np.array(event['action'])
                controller.last_action = active.copy()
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
                  plan_origin_steps=np.asarray(plan_origins, dtype=int),
                  car_predictions=np.asarray(predictions).reshape(-1, n+1, 7),
                  drone_predictions=np.asarray(plans).reshape(-1, 13, n+1),
                  control_predictions=np.asarray(controls).reshape(-1, 4, n),
                  future_car_truth=np.asarray([car[k:k+n+1] for k in plan_origins]).reshape(-1, n+1, 7))
    metrics = base.evaluate(arrays, decisions, cfg, num)
    metrics.update(evaluate_framing(arrays, cfg))
    finite = lambda x: x[np.isfinite(x)]
    metrics.update(controller='framing_region', plant='mujoco_rigid_body', information_mode=mode,
                   arm=arm, schedule_delay_steps=delay_steps, update_period_steps=period,
                   prescribed_delay_steps=latency, prescribed_delay_s=latency*dt,
                   applied_updates=len(apply_steps), initial_hover_intervals=int(np.sum(np.array(origins)<0)),
                   active_drone_state_age_max_s=float(finite(arrays['active_drone_state_age_s']).max()) if len(apply_steps) else None,
                   active_car_message_age_max_s=float(finite(arrays['active_car_message_age_s']).max()) if len(apply_steps) else None,
                   termination=terminated, plant_parameters_and_final_diagnostics=plant.diagnostics(),
                   timing_scope='B: application alignment plus physical-time warm shift. C: fresh zero-latency solve at identical application times. D: stale initial/target state with physical-time warm shift only. All retain the unblocked100ms future-input NLP; actual holds can span2/3 stages. Wall time metadata only. Waiting predictions are diagnostics, not added enforced constraints.')
    return metrics, decisions, arrays, communication_log


def prepare(output):
    output.mkdir(parents=True, exist_ok=False)
    cfg = json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text())
    cfg.update(controllers=['framing_region'], scenario='team_route', information_modes=list(MODES))
    sources = base.manifest(cfg)['source_sha256']
    sources['scripts/run_application_alignment.py'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    baseline=ROOT/'results/computation-delay-20261208'
    rows=[]
    for mode in MODES:
        rows.append(dict(mode=mode,arm='B',delay_steps=0,path=f'{mode}/shared-zero',shared_zero=True))
        for d in [1,2,3]:
            for arm in (['B','C'] if d==1 else ['B','C','D']):
                rows.append(dict(mode=mode,arm=arm,delay_steps=d,path=f'{mode}/{arm}-delay-{d}',shared_zero=False))
    baseline_hashes={}
    for mode in MODES:
        for d in DELAYS:
            for f in ['summary.json','decisions.json','trajectory.npz','communication.json']:
                key=f'{mode}/delay-{d}/{f}'
                baseline_hashes[key]=hashlib.sha256((baseline/key).read_bytes()).hexdigest()
    protocol = dict(timestamp_utc=datetime.now(timezone.utc).isoformat(), config=cfg,
                    modes=list(MODES), delay_steps=list(DELAYS), conditions=18, rows=rows, source_sha256=sources,
                    baseline_archive=str(baseline.relative_to(ROOT)),baseline_data_sha256=baseline_hashes,
                    arms={'A':'Original archived stale state/target, one-stage warm shift; eight records unchanged.',
                          'B':'Application-time alignment plus physical-time warm-start package. Propagate current13-state under active held input for d intervals; car forecast comes only from submission packet and is shifted to same application time.',
                          'C':'Fresh zero-latency solve at exactly the theoretical A/B application schedule, with identical initial hover and physical-time warm shift.',
                          'D':'Stale submission-time state/target, physical-time warm shift only; four d2/3 conditions isolate warm alignment.'},
                    semantics='For d>0, first application at step d and subsequent applications every max(1,d) steps, strictly before180. A/B/D submit before the prescribed latency; C submits at application time. Initial hold[0,0,0,0]. No overlapping jobs. Communication polled every100ms; N+d forecasts must preserve original packet/drop/delivery history. No future state/message read. Each solve slew reference is active committed input; pending solution never replaces this memory. Reject at ready time, never apply failed action.',
                    warm_start='Record previous/new absolute plan origin. Shift all previous state/input/slack arrays by q-1 before original solver one-stage shift; terminal column repeated. First solve has no history. Cold retry clears guesses, without a second external shift. B-vs-D isolates application alignment; D-vs-A isolates physical warm shift.',
                    remaining_mismatch='No move blocking: future NLP inputs remain independently variable every100ms although actual first action holds2/3 stages. Log first-block input spread and held-input rollout versus planned endpoint. Waiting predictions at20ms are diagnostic only, not enforced NLP constraints; independent actual bounds at2ms cover all waiting.',
                    zero_reuse='Execute B0 for each information mode and require all original20 arrays bitwise identical to A0. B/C/D have the same zero-delay state/target/slew/warm/schedule path; unit tests check equivalence. Reuse shared zero without duplicating solver trajectories.',
                    scope='Development conditions, fixed prescribed latency rather than measured runtime. Same accurate predictor, hard plant, cost, bounds, weights and communication. No parameter fitting or blocking/fallback/runtime changes. Retain all full/partial records and independent waiting/application errors before deciding the next intervention.')
    for f in sources:
        dest = output/'source_snapshot'/f; dest.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(ROOT/f, dest)
    (output/'protocol.json').write_text(json.dumps(protocol, indent=2)+'\n')


def execute(output, mode):
    protocol = json.loads((output/'protocol.json').read_text())
    for f, h in protocol['source_sha256'].items():
        assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest() == h
    full = 0
    selected=[r for r in protocol['rows'] if r['mode']==mode]
    for row in selected:
        delay,arm=row['delay_steps'],row['arm']
        out = output/row['path']; out.mkdir(parents=True, exist_ok=False)
        cfg = deepcopy(protocol['config']); cfg['information_modes'] = [mode]
        metrics, events, arrays, communication = simulate(cfg, mode, delay,arm=arm)
        report = base.manifest(cfg)
        report.update(results=[metrics], protocol_sha256=hashlib.sha256((output/'protocol.json').read_bytes()).hexdigest())
        np.savez_compressed(out/'trajectory.npz', **arrays)
        for name, value in [('summary', report), ('decisions', events), ('communication', communication)]:
            (out/f'{name}.json').write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')
        full += int(metrics['completed'])
        print(f'{row["path"]}: {metrics["executed_steps"]}/180 physical intervals, {metrics["applied_updates"]} updates', flush=True)
        for f,h in protocol['source_sha256'].items():assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest()==h,f
    return 0 if full == len(selected) else 2


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True, type=Path); p.add_argument('--prepare', action='store_true')
    p.add_argument('--mode', choices=MODES); a = p.parse_args()
    if a.prepare: prepare(a.output)
    elif a.mode: raise SystemExit(execute(a.output, a.mode))
    else: p.error('Choose --prepare or --mode')
