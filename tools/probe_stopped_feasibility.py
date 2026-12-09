"""Cold/feasibility/restored-objective probes; never execute a command."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import casadi as ca
import numpy as np
from drone_following.controller import SolveFailure, validate_solution
from drone_following.state import DroneState, CarState
from drone_following.tracking_mpc import TrackingMPCController


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--controller', default='framing_region')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--hessian', choices=['exact', 'limited-memory'], default='exact')
    parser.add_argument('--original-only', action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    manifest = json.loads((args.directory/'summary.json').read_text())
    cfg = manifest['config']
    name = args.controller+'--mujoco_rigid_body--current_state_cv'
    archive = args.directory/(name+'.npz')
    arrays = np.load(archive)
    k = len(arrays['inputs'])
    assert k < round(cfg['duration_s']/cfg['dt']), 'Probe only a stopped record'
    settings = dict(cfg['tracking_mpc'], **cfg['framing_mpc'])
    settings.update(visibility_target='box', following_objective='fixed' if args.controller=='framing_fixed' else 'region')
    settings['weights'] = dict(settings['weights'], image_area=float(args.controller=='framing_region_area'))
    controller = TrackingMPCController(cfg['horizon'], cfg['dt'], cfg['constraint_tolerance'], **settings)
    controller.cold_restart_on_failure = False
    controller.opti.solver('ipopt', {'print_time': False, 'expand': True},
                          {'print_level': 0, 'max_iter': 250,
                           'mu_strategy': settings.get('solver_mu_strategy', 'monotone'),
                           'hessian_approximation': args.hessian})
    controller.last_action = arrays['inputs'][-1].copy()
    row = arrays['car'][-1]
    prediction = tuple(CarState((k+j)*cfg['dt'], row[:3]+j*cfg['dt']*row[3:6], row[3:6], row[6]) for j in range(cfg['horizon']+1))
    x = arrays['drone'][-1]
    state = DroneState(x[:3], x[3:6], x[6])
    o = controller.opti
    original = o.f
    reports = []

    def capture(label, reader, elapsed):
        stats = o.stats()
        X = np.asarray(reader(controller.X)); U = np.asarray(reader(controller.U))
        slack = [np.asarray(reader(s)) for s in (controller.slack, controller.region_slack, controller.outer_slack) if s is not None]
        g, lo, hi = (np.asarray(reader(v)).ravel() for v in (o.g, o.lbg, o.ubg))
        residual = float(np.maximum(np.maximum(lo-g, g-hi), 0).max())
        accepted = True
        try:
            validate_solution(X, U, slack, g, lo, hi, stats.get('success', False), cfg['constraint_tolerance'])
        except ValueError:
            accepted = False
        stationarity = ca.gradient(o.f, o.x)+ca.jacobian(o.g, o.x).T@o.lam_g
        record = dict(label=label, accepted=accepted, return_status=stats['return_status'],
                      iterations=stats['iter_count'], wall_s=elapsed,
                      max_constraint_residual=residual,
                      original_objective=float(reader(original)),
                      stationarity_max=float(np.abs(np.asarray(reader(stationarity))).max()))
        primal = np.asarray(reader(o.x))
        np.savez_compressed(args.output/(label+'.npz'), primal=primal, X=X, U=U, g=g, lbg=lo, ubg=hi, lam_g=np.asarray(reader(o.lam_g)))
        reports.append(record)
        print(json.dumps(record), flush=True)
        return primal

    started = time.perf_counter()
    try:
        controller.solve(state, prediction, attitude_rpy=arrays['euler_rpy_rad'][-1],
                         body_angular_velocity=arrays['angular_velocity_body_rad_s'][-1],
                         yaw_reference=float(arrays['yaw_reference_rad'][-1]))
    except SolveFailure:
        pass
    primal = capture('cold_original', o.debug.value, time.perf_counter()-started)
    for label, objective in ([] if args.original_only else [('feasibility_only', ca.MX(0)), ('restored_original', original)]):
        o.minimize(objective)
        o.set_initial(o.x, primal)
        started = time.perf_counter()
        try:
            solution = o.solve(); reader = solution.value
        except RuntimeError:
            reader = o.debug.value
        primal = capture(label, reader, time.perf_counter()-started)
    root = Path(__file__).resolve().parents[1]
    sources = [Path('tools/probe_stopped_feasibility.py'), *[p.relative_to(root) for p in (root/'src/drone_following').glob('*.py')]]
    report = dict(scope='Conditional cold restart at actual stopped state; preserve previous applied input. Feasibility-only objective is diagnostic, not a tracking controller. No command executed, no claim of global infeasibility from a failed probe.',
                  stopped_step=k, config=cfg, hessian=args.hessian, original_only=args.original_only,
                  automatic_retry_disabled=True, input_archive=str(archive),
                  input_sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),
                  source_sha256={str(p):hashlib.sha256((root/p).read_bytes()).hexdigest() for p in sources}, results=reports)
    (args.output/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
