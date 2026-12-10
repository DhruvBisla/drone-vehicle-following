"""Ordinary receding-horizon execution against the MuJoCo rigid-body plant."""
import json
from pathlib import Path
import time

import numpy as np

from .controller import MPCController, SolveFailure
from .forecast import TargetPredictor
from .geometry import nominal_offset, rotation
from .metrics import sample_metrics, state_margins, summarize
from .mujoco_plant import MuJoCoPlant
from .parameters import CAR_SIZE
from .scenario import car_state
from .state import DroneState


def initial_state(cfg):
    car = car_state(0.)
    offset = np.asarray(rotation(0., 0., car.yaw)) @ nominal_offset(cfg['camera'])
    return DroneState(car.position+offset+[0., 0., CAR_SIZE[2]/2], car.velocity, car.yaw)


def simulate(cfg, progress=None):
    started = time.perf_counter()
    controller = MPCController(cfg)
    construction_ms = 1000*(time.perf_counter()-started)
    predictor = TargetPredictor(cfg['horizon'], cfg['dt'])
    plant = MuJoCoPlant(initial_state(cfg), cfg['dt'], cfg['camera']['tilt_deg'])
    previous_input = np.zeros(4)
    steps = round(cfg['duration_s']/cfg['dt'])
    states, quaternions, cars, samples = [], [], [], []
    inputs, predictions, control_predictions, targets, target_times = [], [], [], [], []
    preferred, outer, decisions = [], [], []
    dense_min = state_margins(plant.full_state(), car_state(0.), cfg)

    def observe(current_plant):
        nonlocal dense_min
        margins = state_margins(current_plant.full_state(), car_state(float(current_plant.data.time)), cfg)
        dense_min = np.minimum(dense_min, margins)

    def record(timestamp):
        x, car = plant.full_state(), car_state(timestamp)
        plant.set_car(car)
        states.append(x)
        quaternions.append(plant.quaternion())
        cars.append(np.r_[car.position, car.velocity, car.yaw])
        samples.append(sample_metrics(x, car, cfg))

    record(0.)
    failure = None
    failed_forecast = np.empty((0, 7))
    for k in range(steps):
        timestamp = k*cfg['dt']
        forecast = predictor.predict(car_state(timestamp))
        try:
            solution = controller.solve(states[-1], forecast, previous_input)
        except SolveFailure as error:
            failure = error.diagnostics
            decisions.append(dict(time_s=timestamp, **failure))
            failed_forecast = np.column_stack([forecast.positions, forecast.velocities, forecast.headings])
            break
        decision = dict(time_s=timestamp, **solution.diagnostics)
        decisions.append(decision)
        action = solution.action
        plant.step(action[:3], action[3], observer=observe)
        previous_input = action.copy()
        inputs.append(action)
        predictions.append(solution.states.T)
        control_predictions.append(solution.inputs.T)
        preferred.append(solution.preferred_slack.T)
        outer.append(solution.outer_slack.T)
        targets.append(np.column_stack([forecast.positions, forecast.velocities, forecast.headings]))
        target_times.append(forecast.times)
        record((k+1)*cfg['dt'])
        if progress is not None:
            progress(k+1, steps, decision)
    count, n = len(inputs), cfg['horizon']
    arrays = dict(time=np.arange(count+1)*cfg['dt'], drone=np.array(states), car=np.array(cars),
                  quaternion=np.array(quaternions), inputs=np.array(inputs).reshape(count, 4),
                  drone_predictions=np.array(predictions).reshape(count, n+1, 13),
                  control_predictions=np.array(control_predictions).reshape(count, n, 4),
                  target_predictions=np.array(targets).reshape(count, n+1, 7),
                  target_times=np.array(target_times).reshape(count, n+1),
                  preferred_slack=np.array(preferred).reshape(count, n, 6),
                  outer_slack=np.array(outer).reshape(count, n, 6), failed_forecast=failed_forecast)
    arrays.update({name: np.array([sample[name] for sample in samples]) for name in samples[0]})
    timings = [d['solve_ms'] for d in decisions]
    summary = dict(completed=count == steps, requested_duration_s=cfg['duration_s'],
                   simulated_duration_s=count*cfg['dt'], executed_steps=count, failure=failure,
                   metrics=summarize(arrays, cfg), plant=plant.diagnostics(),
                   minimum_actual_margins=dict(zip(('altitude_m', 'speed_mps', 'tilt_rad', 'center_depth_m'), map(float, dense_min))),
                   actual_margin_sampling_s=plant.physics_dt,
                   controller_construction_ms=construction_ms,
                   solve_ms=dict(mean=float(np.mean(timings)) if timings else None,
                                 maximum=float(np.max(timings)) if timings else None),
                   retries=sum(len(d['attempts'])-1 for d in decisions),
                   wall_time_s=time.perf_counter()-started)
    return arrays, summary, decisions


def run(cfg, output, progress=None):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    (output/'config.json').write_text(json.dumps(cfg, indent=2)+'\n')
    arrays, summary, decisions = simulate(cfg, progress)
    np.savez_compressed(output/'trajectory.npz', **arrays)
    (output/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    (output/'decisions.json').write_text(json.dumps(decisions, indent=2, allow_nan=False)+'\n')
    return summary
