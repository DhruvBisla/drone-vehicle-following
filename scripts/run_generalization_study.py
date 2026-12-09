"""Freeze and execute 22 prospective conditions without controller retuning."""
import argparse
from copy import deepcopy
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import shutil
import numpy as np
import run_tracking_experiment as runner
from drone_following.scenarios import car_trajectory

ROOT = Path(__file__).resolve().parents[1]
ROUTES = ('speed_weave', 'constant_radius_turn')
SEEDS = (11, 29, 47)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare(output):
    output.mkdir(parents=True, exist_ok=False)
    config = ROOT/'configs/framing_inner_loop_smooth_torque.json'
    cfg = json.loads(config.read_text())
    groups = []
    for route in ROUTES:
        for seed in SEEDS:
            c = deepcopy(cfg)
            c.update(scenario=route, information_modes=['delayed_state_cv'])
            c['communication']['seed'] = seed
            groups.append(dict(path=f'{route}/delayed-seed-{seed}', config=c))
        c = deepcopy(cfg)
        c.update(scenario=route, controllers=['framing_region'],
                 information_modes=['current_state_cv', 'perfect_lookahead'])
        groups.append(dict(path=f'{route}/anchors', config=c))
    sources = runner.manifest(cfg)['source_sha256']
    for name in ['scripts/run_generalization_study.py', 'configs/framing_inner_loop_smooth_torque.json']:
        sources[name] = digest(ROOT/name)
    for name in sources:
        dest = output/'source_snapshot'/name
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT/name, dest)
    protocol = dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),
                    baseline_archive='results/smooth-saturation-20261208',
                    conditions=22, routes=list(ROUTES), seeds=list(SEEDS), groups=groups,
                    source_sha256=sources,
                    recipes={'speed_weave': 'x=4t+3(1-cos(.4t)), y=2(1-cos(.7t)); analytic velocities and heading.',
                             'constant_radius_turn': 'Radius18m, speed4m/s, theta=4t/18; x=18sin(theta), y=18(1-cos(theta)); continuous heading=theta.'},
                    scope='First prospective evaluation of these frozen routes/seeds; no tuning after inspection. Three objectives x three delayed-CV loss seeds x two routes =18, plus region current-CV/oracle anchors on each route =4. All18s. No claim of statistical robustness from three seeds.',
                    reporting='All planned records including failures; separate completion, common-prefix objective comparisons, full observed FOV/area/tracking, actual state-bound violations, soft-region excursions and actuator clipping. Preserve original matrix.',
                    decision='No parameter selection from these results. Any later tuning must label these as development data and retain this first evaluation.')
    (output/'protocol.json').write_text(json.dumps(protocol, indent=2)+'\n')
    print(f'Frozen {protocol["conditions"]} conditions in {output}', flush=True)


def execute(output, route):
    protocol = json.loads((output/'protocol.json').read_text())
    for name, value in protocol['source_sha256'].items():
        assert digest(ROOT/name) == value, f'Frozen source changed: {name}'
    completed = 0
    for group in protocol['groups']:
        cfg = group['config']
        if cfg['scenario'] != route:
            continue
        runner.validate_config(cfg)
        out = output/group['path']
        out.mkdir(parents=True, exist_ok=False)
        num = round(cfg['duration_s']/cfg['dt'])
        car = car_trajectory(num+cfg['horizon']+1, cfg['dt'], route)
        report = runner.manifest(cfg)
        report['protocol_sha256'] = digest(output/'protocol.json')
        report['communication_evaluation'] = runner.evaluate_communication(cfg, car, out)
        report['results'] = []
        for controller in cfg['controllers']:
            for mode in cfg['information_modes']:
                metrics, logs, arrays = runner.run(controller, 'mujoco_rigid_body', mode, cfg, car)
                name = f'{controller}--mujoco_rigid_body--{mode}'
                np.savez_compressed(out/f'{name}.npz', **arrays)
                (out/f'{name}-diagnostics.json').write_text(json.dumps(logs, indent=2, allow_nan=False)+'\n')
                report['results'].append(metrics)
                (out/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
                completed += int(metrics['completed'])
                print(f'{group["path"]}/{name}: {metrics["executed_steps"]}/{num}', flush=True)
        for name, value in protocol['source_sha256'].items():
            assert digest(ROOT/name) == value, f'Frozen source changed: {name}'
    return 0 if completed == 11 else 2


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--prepare', action='store_true')
    p.add_argument('--route', choices=ROUTES)
    a = p.parse_args()
    if a.prepare:
        prepare(a.output)
    elif a.route:
        raise SystemExit(execute(a.output, a.route))
    else:
        p.error('Choose --prepare or --route')
