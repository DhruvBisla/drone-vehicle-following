"""Frozen execution semantics with one explicit forecast-channel injection.

Copied from run_application_alignment.simulate; only the optional channel
argument/selection differ. AST normalization and CV regression test this fact.
No global monkey-patching, route-dependent controller or plant change.
"""
import numpy as np
from run_application_alignment import (
    base, state_vector, yaw_camera, SolveFailure, evaluate_framing, MuJoCoPlant,
    car_trajectory, CarState, DroneState, car_box_corners, TrackingMPCController,
    make_inner_loop_step, propagate_hold, align_warm_memory)


def simulate(cfg, mode, delay_steps, controller=None, arm='B', forecast_channel=None):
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
    channel = (forecast_channel if forecast_channel is not None else
               base.information_prediction(mode, n+delay_steps, dt, cfg['communication']))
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
