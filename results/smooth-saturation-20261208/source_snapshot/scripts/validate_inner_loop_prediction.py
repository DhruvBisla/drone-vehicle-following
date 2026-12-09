"""Independent command-driven MuJoCo validation of inner-loop predictors.

No parameter fitting, vehicle-route data, MPC objective or future plant state
is used. Commands and the default five-substep model are frozen in the protocol.
The 2/10-substep variants are discretization checks, not parameter selection.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import importlib.metadata
import inspect
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import time

import casadi as ca
import numpy as np

from drone_following.mujoco_plant import MuJoCoPlant
from drone_following.state import DroneState
from drone_following.tracking_mpc import lag_step

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR', str(ROOT/'.cache/matplotlib'))
os.environ['MPLBACKEND'] = 'Agg'
DT, DURATION, HORIZON, TAU = .1, 10., 20, .182514
DEFAULT_SUBSTEPS = 5
INITIAL = [0., 0., 100., 0., 0., 0., .2]
STATE13 = ['px', 'py', 'pz', 'vx', 'vy', 'vz', 'yaw', 'roll', 'pitch',
           'omega_body_x', 'omega_body_y', 'omega_body_z', 'yaw_reference']
MODEL_ORDER = ('lag', 'inner_5', 'inner_2', 'inner_10')
MODEL_LABELS = {'lag': 'Legacy attitude lag', 'inner_5': 'Inner loop: 5 substeps (frozen default)',
                'inner_2': 'Inner loop: 2 substeps', 'inner_10': 'Inner loop: 10 substeps'}
SOURCE_FILES = ['scripts/validate_inner_loop_prediction.py', 'src/drone_following/inner_loop_model.py',
                'src/drone_following/mujoco_plant.py', 'src/drone_following/tracking_mpc.py',
                'src/drone_following/state.py', 'models/tracking_quadrotor.xml', 'pyproject.toml', 'uv.lock']


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')


def predefined_scenarios():
    """All command recipes are exogenous, deterministic and declared up front."""
    t = np.arange(round(DURATION/DT))*DT
    zero = np.zeros((len(t), 4))
    cases = []
    cases.append(dict(name='hover', group='consistency', commands=zero.copy(),
                      recipe='All four commands zero for 10 s.'))
    axis = zero.copy()
    blocks = [(1., 2.5, 0, 2.), (2.5, 4., 0, -2.), (4., 5.5, 1, 2.),
              (5.5, 7., 1, -2.), (7., 8., 2, 1.), (8., 9., 2, -1.)]
    for start, stop, coordinate, value in blocks:
        axis[(t >= start) & (t < stop), coordinate] = value
    cases.append(dict(name='axis_steps', group='consistency', commands=axis,
                      recipe='Zero except ax=+2 on [1,2.5), -2 on [2.5,4); ay=+2 on [4,5.5), -2 on [5.5,7); az=+1 on [7,8), -1 on [8,9). SI units.'))
    sinusoid = np.column_stack([2.5*np.sin(2*np.pi*.35*t), 2.*np.sin(2*np.pi*.5*t+.3),
                                .7*np.sin(2*np.pi*.4*t), .9*np.sin(2*np.pi*.25*t)])
    cases.append(dict(name='coupled_sinusoid', group='validation', commands=sinusoid,
                      recipe='[ax,ay,az,yaw_rate] = [2.5 sin(2pi*.35t), 2 sin(2pi*.5t+.3), .7 sin(2pi*.4t), .9 sin(2pi*.25t)]. SI units.'))
    phase = 2*np.pi*(.15*t+.5*.065*t*t)
    chirp = np.column_stack([2.8*np.sin(phase), 2.4*np.sin(phase+.7),
                            .8*np.sin(.6*phase), 1.2*np.sin(.75*phase+.2)])
    cases.append(dict(name='coupled_chirp', group='validation', commands=chirp,
                      recipe='phi=2pi*(.15t+.5*.065t^2); commands=[2.8 sin(phi),2.4 sin(phi+.7),.8 sin(.6phi),1.2 sin(.75phi+.2)]. SI units.'))
    reversal = zero.copy()
    for start, stop, command in [(1., 3., [3., 2., .3, 1.5]), (3., 5., [-3., 2., -.4, -1.5]),
                                  (5., 7., [-3., -2., .3, 1.5]), (7., 9., [3., -2., -.4, -1.5])]:
        reversal[(t >= start) & (t < stop)] = command
    cases.append(dict(name='yaw_reversal_tilt_steps', group='stress', commands=reversal,
                      recipe='Zero outside [1,9). Commands on successive 2 s blocks: [3,2,.3,1.5], [-3,2,-.4,-1.5], [-3,-2,.3,1.5], [3,-2,-.4,-1.5]. SI units.'))
    for case in cases:
        case['command_checks'] = check_commands(case['commands'])
        case['commands_sha256'] = hashlib.sha256(case['commands'].astype('<f8').tobytes()).hexdigest()
    return cases


def check_commands(commands):
    if commands.shape != (round(DURATION/DT), 4) or not np.isfinite(commands).all():
        raise ValueError('Invalid command matrix')
    force = commands[:, :3]+[0., 0., 9.81]
    horizontal = np.linalg.norm(force[:, :2], axis=1)
    cone_margin = force[:, 2]*np.tan(np.deg2rad(35.))-horizontal
    thrust_margin = 25.-np.linalg.norm(force, axis=1)
    if (np.abs(commands[:, :3]).max() > 6.+1e-12 or np.abs(commands[:, 3]).max() > 2.+1e-12
            or cone_margin.min() < -1e-12 or thrust_margin.min() < -1e-12 or force[:, 2].min() <= 0):
        raise ValueError('A predefined command violates the existing command/force limits')
    return {'max_abs_acceleration_components_mps2': np.abs(commands[:, :3]).max(axis=0).tolist(),
            'max_abs_yaw_rate_rad_s': float(np.abs(commands[:, 3]).max()),
            'minimum_35deg_cone_margin_mps2': float(cone_margin.min()),
            'minimum_25mps2_force_magnitude_margin_mps2': float(thrust_margin.min()), 'passed': True}


def plant_sample(plant):
    state, diag = plant.state(), plant.diagnostics()
    rpy = diag['euler_rpy_rad']
    vector = np.r_[state.position, state.velocity, state.yaw, rpy[:2],
                   diag['angular_velocity_body_rad_s'], diag['yaw_reference_rad']]
    if vector.shape != (13,) or not np.isfinite(vector).all():
        raise ValueError('Invalid 13-state plant sample')
    return vector, np.array(diag['quaternion_wxyz']), diag


def simulate(commands):
    initial = np.array(INITIAL)
    plant = MuJoCoPlant(DroneState(initial[:3], initial[3:6], initial[6]), DT)
    states, quaternions, contacts, diagnostics = [], [], [], []
    for k in range(len(commands)+1):
        state, quaternion, diag = plant_sample(plant)
        states.append(state); quaternions.append(quaternion)
        contacts.append(int(plant.data.ncon)); diagnostics.append(diag)
        if k < len(commands):
            plant.step(commands[k, :3], commands[k, 3])
    if any(contacts):
        raise ValueError('Plant contacted geometry; independent free-flight protocol invalid')
    arrays = {'truth_state13': np.array(states), 'truth_quaternion_wxyz': np.array(quaternions),
              'contact_count': np.array(contacts), 'time_s': np.arange(len(commands)+1)*DT,
              'commands': commands.copy(),
              'thrust_saturation_physics_steps_cumulative': np.array([d['thrust_saturation_steps'] for d in diagnostics]),
              'torque_saturation_physics_steps_cumulative': np.array([d['torque_saturation_steps'] for d in diagnostics]),
              'last_applied_thrust_N': np.array([d['last_thrust_N'] for d in diagnostics]),
              'last_applied_torque_body_Nm': np.array([d['last_torque_body_Nm'] for d in diagnostics])}
    metadata = {'initial_diagnostics': diagnostics[0], 'final_diagnostics': diagnostics[-1],
                'minimum_altitude_m': float(arrays['truth_state13'][:, 2].min()),
                'max_speed_mps': float(np.linalg.norm(arrays['truth_state13'][:, 3:6], axis=1).max()),
                'max_abs_roll_pitch_deg': np.rad2deg(np.abs(arrays['truth_state13'][:, 7:9]).max(axis=0)).tolist(),
                'no_contacts': True}
    return arrays, metadata


def quaternion_rotations(q):
    w, x, y, z = np.asarray(q).T
    return np.stack([1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w),
                     2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w),
                     2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)], axis=-1).reshape(-1, 3, 3)


def euler_rotations(state):
    yaw, roll, pitch = state[:, 6], state[:, 7], state[:, 8]
    cy, sy, cr, sr, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    return np.stack([cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr,
                     sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr,
                     -sp, cp*sr, cp*cr], axis=-1).reshape(-1, 3, 3)


def errors(predicted, truth, truth_quaternion):
    """Geodesic rotation error uses independent quaternion truth, not Euler subtraction."""
    if predicted.ndim != 2 or predicted.shape[0] != truth.shape[0] or predicted.shape[1] not in (9, 13):
        raise ValueError('Prediction/ground-truth shape mismatch')
    if not np.isfinite(predicted).all():
        raise ValueError('A predictor produced non-finite states')
    rotation_error = euler_rotations(predicted).transpose(0, 2, 1) @ quaternion_rotations(truth_quaternion)
    geodesic = np.arccos(np.clip((np.trace(rotation_error, axis1=1, axis2=2)-1.)/2., -1., 1.))
    delta = predicted[:, :9]-truth[:, :9]
    delta[:, 6:9] = np.arctan2(np.sin(delta[:, 6:9]), np.cos(delta[:, 6:9]))
    rms = lambda value: float(np.sqrt(np.mean(np.asarray(value)**2)))
    result = {'samples': len(truth),
              'position_vector_rmse_m': rms(np.linalg.norm(delta[:, :3], axis=1)),
              'position_vector_max_m': float(np.linalg.norm(delta[:, :3], axis=1).max()),
              'velocity_vector_rmse_mps': rms(np.linalg.norm(delta[:, 3:6], axis=1)),
              'velocity_vector_max_mps': float(np.linalg.norm(delta[:, 3:6], axis=1).max()),
              'vertical_velocity_rmse_mps': rms(delta[:, 5]),
              'vertical_velocity_bias_mps': float(delta[:, 5].mean()),
              'vertical_velocity_max_abs_error_mps': float(np.abs(delta[:, 5]).max()),
              'attitude_geodesic_rmse_deg': float(np.rad2deg(rms(geodesic))),
              'attitude_geodesic_max_deg': float(np.rad2deg(geodesic.max())),
              'yaw_wrapped_rmse_deg': float(np.rad2deg(rms(delta[:, 6]))),
              'body_omega_vector_rmse_rad_s': None, 'yaw_reference_rmse_rad': None}
    if predicted.shape[1] == 13:
        result['body_omega_vector_rmse_rad_s'] = rms(np.linalg.norm(predicted[:, 9:12]-truth[:, 9:12], axis=1))
        result['yaw_reference_rmse_rad'] = rms(predicted[:, 12]-truth[:, 12])
    return result


def predict_and_measure(arrays, functions):
    truth, quaternion, commands = arrays['truth_state13'], arrays['truth_quaternion_wxyz'], arrays['commands']
    starts = np.arange(len(commands)-HORIZON+1)
    arrays['horizon_start_steps'] = starts
    future_truth = np.stack([truth[k+1:k+HORIZON+1] for k in starts])
    future_quaternion = np.stack([quaternion[k+1:k+HORIZON+1] for k in starts])
    metrics = {}
    for model in MODEL_ORDER:
        function = functions[model]
        dimension = 9 if model == 'lag' else 13
        began = time.perf_counter()
        # Each one-step prediction consumes only that step's current state.
        one_step = np.stack([np.asarray(function(truth[k, :dimension], commands[k])).ravel()
                             for k in range(len(commands))])
        # Every open-loop window resets once. No ground-truth state is read
        # inside the horizon loop; future values below are evaluation only.
        rollouts = np.empty((len(starts), HORIZON+1, dimension))
        for window, k in enumerate(starts):
            rollouts[window, 0] = truth[k, :dimension]
            for j in range(HORIZON):
                rollouts[window, j+1] = np.asarray(function(rollouts[window, j], commands[k+j])).ravel()
        arrays[f'one_step__{model}'] = one_step
        arrays[f'rollout__{model}'] = rollouts
        metrics[model] = {'state_dimension': dimension,
                          'one_step': errors(one_step, truth[1:], quaternion[1:]),
                          'rollout_all_horizons': errors(rollouts[:, 1:].reshape(-1, dimension), future_truth.reshape(-1, 13), future_quaternion.reshape(-1, 4)),
                          'rollout_terminal_2s': errors(rollouts[:, -1], future_truth[:, -1], future_quaternion[:, -1]),
                          'by_horizon': [dict(horizon_steps=j+1, horizon_s=(j+1)*DT,
                                              **errors(rollouts[:, j+1], future_truth[:, j], future_quaternion[:, j])) for j in range(HORIZON)],
                          'prediction_evaluation_wall_s': time.perf_counter()-began}
    return metrics


def source_manifest():
    paths = {name: ROOT/name for name in SOURCE_FILES}
    missing = [name for name, path in paths.items() if not path.is_file()]
    if missing:
        raise ValueError(f'Missing source dependencies: {missing}')
    return {name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in paths.items()}


def git_context():
    environment = dict(os.environ)
    environment.pop('GIT_CONFIG_COUNT', None)
    result = {}
    for key, command in [('commit', ['git', 'rev-parse', 'HEAD']), ('status', ['git', 'status', '--short'])]:
        process = subprocess.run(command, cwd=ROOT, env=environment, text=True, capture_output=True, check=False)
        result[key] = process.stdout.strip() if process.returncode == 0 else None
    return result


def write_reports(directory, protocol, results):
    import csv
    rows = []
    for result in results:
        for model, metrics in result['metrics'].items():
            for evaluation in ('one_step', 'rollout_all_horizons', 'rollout_terminal_2s'):
                rows.append(dict(scenario=result['name'], group=result['group'], model=model,
                                 evaluation=evaluation, **metrics[evaluation]))
    with (directory/'metrics.csv').open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    lines = ['# Independent inner-loop prediction validation', '',
             'Five command-driven 10 s free-flight scenarios, independent of the car-following routes and MPC costs. '
             'No parameter fitting or tuning was performed on these runs. Hover and isolated axis steps are consistency checks; '
             'the coupled sinusoid/chirp are validation inputs and yaw reversal with tilt steps is stress testing. '
             'They are synthetic simulation evidence, not hardware validation.', '',
             f'The new predictor default is frozen at {DEFAULT_SUBSTEPS} substeps per {DT:g} s. The 2/10-substep cases are reported only as discretization checks. '
             f'The prior attitude-lag time constant is held at {TAU:g} s; it was not refitted here.', '',
             'One-step predictions reset from the currently sampled actual state. Each 2 s prediction resets only at its window start and then propagates '
             'the same 20 predefined commands without further truth-state access. New predictors additionally receive current body angular velocity and the current yaw-reference state; '
             'the 9-state legacy model cannot represent these, so its omega/reference metrics are N/A. All overlapping windows are reported; they are not independent statistical trials.', '',
             'Position/velocity RMSE means RMS Euclidean vector error. Attitude error is the SO(3) geodesic angle from predicted Euler rotation to actual MuJoCo quaternion. '
             'Angles are wrapped only for the separately reported yaw component error. No car trajectory or future car information enters this study.', '',
             '## Frozen default versus legacy', '',
             '| Scenario | Group | Prediction | Position RMSE lag / new [m] | Velocity RMSE lag / new [m/s] | Vertical velocity RMSE lag / new [m/s] | Attitude RMSE lag / new [deg] |',
             '|---|---|---|---:|---:|---:|---:|']
    for result in results:
        for evaluation, label in [('one_step', '0.1 s reset'), ('rollout_terminal_2s', '2 s open loop')]:
            old, new = (result['metrics'][model][evaluation] for model in ('lag', 'inner_5'))
            fields = ('position_vector_rmse_m', 'velocity_vector_rmse_mps', 'vertical_velocity_rmse_mps', 'attitude_geodesic_rmse_deg')
            values = ' | '.join(f"{old[field]:.5g} / {new[field]:.5g}" for field in fields)
            lines.append(f"| {result['name']} | {result['group']} | {label} | {values} |")
    lines += ['', '## Discretization check at 2 s', '',
              '| Scenario | Substeps | Position RMSE [m] | Velocity RMSE [m/s] | Attitude RMSE [deg] | Body omega RMSE [rad/s] |',
              '|---|---:|---:|---:|---:|---:|']
    for result in results:
        for substeps in (2, 5, 10):
            m = result['metrics'][f'inner_{substeps}']['rollout_terminal_2s']
            lines.append(f"| {result['name']} | {substeps} | {m['position_vector_rmse_m']:.5g} | {m['velocity_vector_rmse_mps']:.5g} | "
                         f"{m['attitude_geodesic_rmse_deg']:.5g} | {m['body_omega_vector_rmse_rad_s']:.5g} |")
    lines += ['', 'The continuous predictor uses the same illustrative inner-loop structure and physical parameters, but its RK4 substeps differ from '
              'MuJoCo implicitfast integration and the plant’s 2 ms pre-incremented yaw-reference loop. Small discretization error is expected. '
              'The source snapshot, function signature, package versions, command recipes/hashes and full plant diagnostics are recorded for reproduction.', '',
              'Files: `protocol.json` freezes scenarios/settings; `summary.json` contains all metrics; each scenario `.npz` contains actual states/quaternions, '
              'commands, one-step predictions and all open-loop predicted states; `metrics.csv` is the long-form table. '
              '`prediction-horizons.png/.pdf` compares error versus horizon on validation/stress cases; `commands.png/.pdf` shows the independent command inputs.', '',
              'This validation does not establish MPC solve speed, closed-loop success, recursive feasibility, robustness to noise/unknown actuator state, or physical flight safety.', '']
    (directory/'README.md').write_text('\n'.join(lines))
    plot_results(directory, results)


def plot_results(directory, results):
    import matplotlib.pyplot as plt
    colors = {'lag': '#7c687c', 'inner_5': '#237e76', 'inner_2': '#bd874c', 'inner_10': '#4c79a9'}
    selected = [r for r in results if r['group'] in ('validation', 'stress')]
    fields = [('position_vector_rmse_m', 'Position RMSE [m]'), ('velocity_vector_rmse_mps', 'Velocity RMSE [m/s]'),
              ('attitude_geodesic_rmse_deg', 'Attitude RMSE [deg]')]
    fig, axes = plt.subplots(len(selected), 3, figsize=(12, 8.6), squeeze=False, layout='constrained')
    for row, result in enumerate(selected):
        for col, (field, label) in enumerate(fields):
            ax = axes[row, col]
            for model in MODEL_ORDER:
                metrics = result['metrics'][model]['by_horizon']
                ax.plot([m['horizon_s'] for m in metrics], [m[field] for m in metrics], color=colors[model],
                        lw=2.1 if model == 'inner_5' else 1.4, ls='-' if model in ('lag', 'inner_5') else '--', label=MODEL_LABELS[model])
            ax.set_title(result['name'].replace('_', ' '), fontsize=10)
            ax.set_ylabel(label); ax.set_xlabel('Prediction horizon [s]'); ax.set_ylim(bottom=0)
            ax.grid(alpha=.2)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='outside lower center', ncol=2, frameon=False, fontsize=9)
    fig.suptitle('Independent exogenous-command prediction validation\nOpen-loop horizons start from actual state once; default substeps remain frozen at 5', fontsize=12)
    fig.savefig(directory/'prediction-horizons.png', dpi=180); fig.savefig(directory/'prediction-horizons.pdf'); plt.close(fig)
    fig, axes = plt.subplots(len(results), 2, figsize=(11, 11), sharex=True, squeeze=False, layout='constrained')
    for row, result in enumerate(results):
        with np.load(directory/f"{result['name']}.npz", allow_pickle=False) as arrays:
            commands = arrays['commands']
        time = np.arange(len(commands))*DT
        for axis, label in enumerate(('ax', 'ay', 'az')):
            axes[row, 0].step(time, commands[:, axis], where='post', label=label, lw=1.1)
        axes[row, 1].step(time, commands[:, 3], where='post', color='#856b86', lw=1.3)
        axes[row, 0].set_ylabel('Acceleration [m/s²]'); axes[row, 1].set_ylabel('Yaw rate [rad/s]')
        for ax in axes[row]:
            ax.set_title(result['name'].replace('_', ' ')+' / '+result['group'], fontsize=10); ax.grid(alpha=.2)
    axes[0, 0].legend(ncol=3, frameon=False, fontsize=8)
    for ax in axes[-1]: ax.set_xlabel('Simulation time [s]')
    fig.suptitle('Predefined commands: no car route and no parameter fitting', fontsize=12)
    fig.savefig(directory/'commands.png', dpi=160); fig.savefig(directory/'commands.pdf'); plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='New output directory; existing nonempty directories are refused')
    args = parser.parse_args()
    if args.output.exists() and any(args.output.iterdir()):
        parser.error('Use a fresh output directory to preserve validation evidence')
    cases = predefined_scenarios()
    from drone_following.inner_loop_model import make_inner_loop_step
    sources = source_manifest()
    args.output.mkdir(parents=True, exist_ok=True)
    for name in sources:
        target = args.output/'source_snapshot'/name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT/name, target)
        if hashlib.sha256(target.read_bytes()).hexdigest() != sources[name]:
            raise RuntimeError('Source changed while snapshotting; rerun in a fresh directory')
    protocol = {'kind': 'Independent exogenous-command predictor validation; no fitting or closed-loop MPC',
                'timestamp_utc': datetime.now(timezone.utc).isoformat(), 'dt_s': DT, 'duration_s': DURATION,
                'open_loop_horizon_steps': HORIZON, 'default_inner_loop_substeps_frozen': DEFAULT_SUBSTEPS,
                'discretization_only_substeps': [2, 10], 'legacy_attitude_tau_s': TAU,
                'initial_state7': INITIAL, 'state13_order': STATE13,
                'initialization_scope': 'Only the current truth state, body omega and yaw reference at the start of each prediction. No future truth resets within a 20-command rollout.',
                'parameter_selection_scope': 'No training/fitting here. All cases and default substeps fixed before simulation. Legacy tau retained from prior identification; validation/stress cases never select parameters.',
                'inner_loop_function_signature': str(inspect.signature(make_inner_loop_step)),
                'inner_loop_function_defaults': {name: parameter.default for name, parameter in inspect.signature(make_inner_loop_step).parameters.items()},
                'scenarios': [{k: v for k, v in case.items() if k != 'commands'} for case in cases],
                'source_sha256': sources, 'git': git_context(),
                'runtime': {'python': sys.version, 'platform': platform.platform(),
                            'packages': {name: importlib.metadata.version(name) for name in ('numpy', 'casadi', 'mujoco')}}}
    write_json(args.output/'protocol.json', protocol)
    x, u = ca.MX.sym('x', 9), ca.MX.sym('u', 4)
    functions = {'lag': ca.Function('legacy_fixed_tau_step', [x, u], [lag_step(x, u, DT, TAU)])}
    functions.update({f'inner_{steps}': make_inner_loop_step(dt=DT, substeps=steps) for steps in (5, 2, 10)})
    results = []
    for case in cases:
        arrays, plant_metadata = simulate(case['commands'])
        metrics = predict_and_measure(arrays, functions)
        np.savez_compressed(args.output/f"{case['name']}.npz", **arrays)
        result = {k: v for k, v in case.items() if k != 'commands'}
        result.update(plant=plant_metadata, actual_steps=len(case['commands']), open_loop_windows=len(arrays['horizon_start_steps']), metrics=metrics)
        results.append(result)
        write_json(args.output/'summary.json', {'protocol_file': 'protocol.json', 'expected_scenarios': len(cases), 'completed_scenarios': len(results), 'results': results})
        print(json.dumps({'scenario': case['name'], 'steps': len(case['commands']),
                          'one_step_velocity_rmse_lag_new': [metrics[m]['one_step']['velocity_vector_rmse_mps'] for m in ('lag', 'inner_5')],
                          'terminal_2s_velocity_rmse_lag_new': [metrics[m]['rollout_terminal_2s']['velocity_vector_rmse_mps'] for m in ('lag', 'inner_5')]}), flush=True)
    # Snapshots, rather than the live checkout, own the reproduction evidence.
    after = source_manifest()
    write_json(args.output/'source-status-at-completion.json', {'source_snapshot_verified': True,
               'live_files_changed_during_run': [name for name in sources if sources[name] != after[name]], 'end_source_sha256': after})
    write_reports(args.output, protocol, results)
    print(f'Saved independent predictor validation in {args.output}', flush=True)


if __name__ == '__main__':
    main()
