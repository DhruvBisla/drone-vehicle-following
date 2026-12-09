"""Matched monotone/adaptive IPOPT comparison with the same 13-state MPC.

Requires complete 18-condition archives on each side. Numerical unsuccessful
stops remain in the matrix; administrative interruptions are rejected. Pairwise quality uses common prefixes; full
observed metrics and shared-machine timing retain their own coverage.
"""
import argparse
from copy import deepcopy
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np

from summarize_outer_feasibility import (CONTROLLERS, LABELS, MODE_LABELS, ROOT, ROUTES,
                                         format_number, observed_metrics, prefix_metrics,
                                         read_arrays, read_json, run_key, write_csv)
from summarize_inner_loop_study import STRICT_SOURCES, one_step_errors, validate_arrays

STRATEGIES = ('monotone', 'adaptive')
COLORS = {'monotone': '#856b88', 'adaptive': '#287f79'}
SOLVER_STRICT_SOURCES = (*STRICT_SOURCES, 'src/drone_following/inner_loop_model.py')


def reject_administrative_evidence(value, label):
    """Do not turn an external interruption into solver-failure evidence.

    Recognizes the actual interruption.json schema and the same annotation
    embedded in summaries/audits/logs. Free-form reason text is not guessed.
    """
    if isinstance(value, dict):
        for key in ('return_status', 'last_status'):
            if value.get(key) in ('NonIpopt_Exception_Thrown', 'User_Requested_Stop'):
                raise ValueError(f'Administrative or external interruption is not a numerical experiment result: {label}/{key}')
        for key in ('classification', 'termination_kind', 'stop_kind'):
            classification = str(value.get(key, '')).lower().replace('-', '_').replace(' ', '_')
            if classification.startswith('administrative_') or classification == 'administrative':
                raise ValueError(f'Administrative termination annotation in {label}/{key}')
        if value.get('experimental_failure_evidence') is False or value.get('administrative_stop') is True:
            raise ValueError(f'Administrative/nonexperimental termination evidence in {label}')
        for key, child in value.items():
            if isinstance(child, (dict, list)):
                reject_administrative_evidence(child, f'{label}/{key}')
    elif isinstance(value, list):
        for index, child in enumerate(value):
            reject_administrative_evidence(child, f'{label}/{index}')


def check_strict_sources(original, candidate):
    for key in SOLVER_STRICT_SOURCES:
        if key not in original['source_sha256'] or original['source_sha256'][key] != candidate['source_sha256'].get(key):
            raise ValueError(f'Physical, communication/scenario or predictor source changed: {key}')


def matched_config(config):
    config = deepcopy(config)
    config.pop('description', None)
    config['tracking_mpc'].pop('solver_mu_strategy', None)
    for key in ('controllers', 'plants', 'information_modes'):
        config[key] = sorted(config[key])
    return config


def load_study(monotone_root, adaptive_root):
    roots = {'monotone': monotone_root, 'adaptive': adaptive_root}
    reports, loaded, runs, evidence = {}, {}, [], []
    for strategy, root in roots.items():
        for name in ('interruption.json', 'audit.json'):
            annotation = root/name
            if annotation.exists():
                reject_administrative_evidence(read_json(annotation), str(annotation))
    for route, strategy in itertools.product(ROUTES, STRATEGIES):
        folder = roots[strategy]/route
        path = folder/'summary.json'; report = read_json(path); cfg = report['config']
        reject_administrative_evidence(report, str(path))
        for name in ('interruption.json', 'audit.json'):
            annotation = folder/name
            if annotation.exists():
                reject_administrative_evidence(read_json(annotation), str(annotation))
        expected = set(itertools.product(CONTROLLERS, ('mujoco_rigid_body',), MODE_LABELS))
        actual = [run_key(result) for result in report['results']]
        if set(actual) != expected or len(actual) != len(expected):
            raise ValueError(f'Incomplete or duplicate matrix: {path}: {len(actual)}/{len(expected)}')
        configured = set(itertools.product(cfg['controllers'], cfg['plants'], cfg['information_modes']))
        if configured != expected or cfg.get('scenario') != route:
            raise ValueError('Unexpected condition set or route')
        if cfg['tracking_mpc'].get('prediction_model') != 'inner_loop' or cfg['tracking_mpc'].get('inner_loop_substeps') != 5:
            raise ValueError('Both strategies require the same 13-state inner-loop predictor with five substeps')
        if cfg['tracking_mpc'].get('solver_mu_strategy', 'monotone') != strategy:
            raise ValueError('Configured mu strategy disagrees with archive directory')
        if cfg['framing_mpc'].get('outer_constraint_mode') != 'soft' or cfg['framing_mpc'].get('vertical_braking_guard') is not None:
            raise ValueError('Both archives must use soft outer region without a braking reserve')
        reports[strategy, route] = report
        evidence.append({'strategy': strategy, 'route': route, 'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
        for result in report['results']:
            key = run_key(result); name = '--'.join(key)
            arrays = read_arrays(folder/f'{name}.npz'); logs = read_json(folder/f'{name}-diagnostics.json')
            reject_administrative_evidence(logs, f'{folder}/{name}-diagnostics.json')
            validate_arrays(arrays, logs, cfg, 'inner_loop', result)
            for row in logs:
                solver = row['solver']
                # Historical failure records only include status/reason/time.
                if solver['accepted'] and solver.get('solver_mu_strategy', 'monotone') != strategy:
                    raise ValueError('Accepted solver log disagrees with configured mu strategy')
            failed = [row for row in logs if not row['solver']['accepted']]
            if len(failed) != result['failed_solves'] or len(failed) > 1:
                raise ValueError('Unexpected failure accounting')
            if failed and (failed[0] is not logs[-1] or failed[0]['step'] != len(arrays['inputs'])):
                raise ValueError('Failure must be the last attempt after saved accepted commands')
            metrics = observed_metrics(arrays, result, logs, cfg, 'soft')
            prediction_errors = one_step_errors(arrays)
            steps = len(arrays['inputs'])
            runs.append(dict(strategy=strategy, route=route, controller=key[0], plant=key[1], information_mode=key[2],
                             completed=result['completed'], executed_steps=steps, requested_steps=result['requested_steps'],
                             observed_duration_s=steps*cfg['dt'], observed_state_samples=steps+1,
                             failure_status=failed[0]['solver']['return_status'] if failed else None,
                             failure_time_s=failed[0]['time_s'] if failed else None,
                             last_attempt_status=logs[-1]['solver']['return_status'] if logs else None,
                             one_step_error_scope='Same predictor, evaluated on each strategy own realized states and executed commands; not common state/input data.',
                             **metrics, **{f'one_step_{k}': v for k, v in prediction_errors.items()}))
            loaded[strategy, route, *key] = arrays
    pairs, source_differences = [], []
    for route in ROUTES:
        old, new = reports['monotone', route], reports['adaptive', route]
        if matched_config(old['config']) != matched_config(new['config']):
            raise ValueError(f'Configuration differs beyond solver_mu_strategy/description/condition-list order: {route}')
        check_strict_sources(old, new)
        source_keys = old['source_sha256'].keys() | new['source_sha256'].keys()
        changes = sorted(key for key in source_keys if old['source_sha256'].get(key) != new['source_sha256'].get(key))
        source_differences.append({'route': route, 'changed_or_added_files': changes,
                                  'scope': 'Strict physical/communication/scenario/predictor sources match. Other differences are recorded; hashes alone do not establish that only solver-selection lines changed.'})
        for mode in MODE_LABELS:
            histories = [read_arrays(roots[strategy]/route/f'communication--{mode}.npz') for strategy in STRATEGIES]
            if histories[0].keys() != histories[1].keys() or any(
                not np.array_equal(histories[0][key], histories[1][key], equal_nan=True) for key in histories[0]
            ):
                raise ValueError(f'Communication realization mismatch: {route}/{mode}')
        for controller, mode in itertools.product(CONTROLLERS, MODE_LABELS):
            key = (controller, 'mujoco_rigid_body', mode)
            arrays = {strategy: loaded[strategy, route, *key] for strategy in STRATEGIES}
            steps = min(len(a['inputs']) for a in arrays.values())
            if not np.array_equal(arrays['monotone']['car'][:steps+1], arrays['adaptive']['car'][:steps+1]):
                raise ValueError('Ground-truth car trajectory differs in the common prefix')
            pair = dict(route=route, controller=controller, plant=key[1], information_mode=mode,
                        common_prefix_steps=steps, common_prefix_duration_s=steps*new['config']['dt'])
            for strategy in STRATEGIES:
                row = next(r for r in runs if (r['strategy'], r['route'], r['controller'], r['information_mode']) == (strategy, route, controller, mode))
                pair.update({f'{strategy}_{k}': row[k] for k in ('completed', 'executed_steps', 'requested_steps', 'failure_status')})
                metrics = prefix_metrics(arrays[strategy], reports[strategy, route]['config'], steps)
                metrics.update({f'one_step_{k}': v for k, v in one_step_errors(arrays[strategy], steps).items()})
                pair.update({f'{strategy}_prefix_{k}': v for k, v in metrics.items()})
            pairs.append(pair)
    return runs, pairs, reports, loaded, evidence, source_differences


def write_report(output, roots, runs, pairs, counts):
    lines = ['# IPOPT barrier-strategy comparison with the same inner-loop MPC', '',
             f"Completed requested runs: monotone {counts['monotone']['completed']}/{counts['monotone']['runs']}; adaptive {counts['adaptive']['completed']}/{counts['adaptive']['runs']}.", '',
             'Both variants use the same 13-state predictor with five integration substeps, current angular-velocity/yaw-reference feedback, '
             'soft outer region, objectives, constraints, physical plant, initial conditions and communication realization. The declared configuration '
             'difference is `tracking_mpc.solver_mu_strategy`. Both retain the existing exact-Hessian formulation and success/residual gate; no rejected command is executed.', '',
             '## Common-prefix quality comparisons', '',
             'M = monotone; A = adaptive. Metrics use each pair’s shorter observed duration, including initialization. Completion and unsuccessful solver stops '
             'are reported separately. An archive with a partial experiment matrix is rejected. External/administrative interruptions, including '
             '`NonIpopt_Exception_Thrown` and explicit nonexperimental termination annotations, are rejected rather than counted as solver-failure evidence.', '',
             '| Route | Objective | Information | M steps | A steps | Common duration [s] | Box outside M / A [%] | Preferred-region RMS M / A [m] | Area error RMS M / A |',
             '|---|---|---|---:|---:|---:|---:|---:|---:|']
    for p in pairs:
        values = lambda field, digits: f"{format_number(p['monotone_prefix_'+field], digits)} / {format_number(p['adaptive_prefix_'+field], digits)}"
        lines.append(f"| {p['route']} | {LABELS[p['controller']]} | {MODE_LABELS[p['information_mode']]} | "
                     f"{p['monotone_executed_steps']}/{p['monotone_requested_steps']} | {p['adaptive_executed_steps']}/{p['adaptive_requested_steps']} | "
                     f"{p['common_prefix_duration_s']:g} | {values('box_out_pct',1)} | {values('preferred_region_rms_m',3)} | {values('area_relative_error_rms',3)} |")
    lines += ['', '## Full observed coverage and one-step errors', '',
              'Every row uses that strategy’s own trajectory and commands, with its own observed duration. The predictor is identical, but solver choices can '
              'lead to different trajectories; these errors are therefore not a controlled predictor benchmark on common inputs. '
              'One-step errors compare saved prediction stage 1 with the next actual state. Position/velocity metrics are vector-norm RMSE; yaw is wrapped.', '',
              '| Route | Objective | Information | Strategy | Steps | Last failure | Box outside [%] | Min altitude [m] | Max outer distance [m] | Velocity error RMS [m/s] | Yaw error RMS [deg] | Solve p95 [ms] |',
              '|---|---|---|---|---:|---|---:|---:|---:|---:|---:|---:|']
    for r in runs:
        lines.append(f"| {r['route']} | {LABELS[r['controller']]} | {MODE_LABELS[r['information_mode']]} | {r['strategy']} | "
                     f"{r['executed_steps']}/{r['requested_steps']} | {r['failure_status'] or 'none'} | {r['observed_box_out_pct']:.1f} | "
                     f"{r['observed_min_altitude_m']:.3f} | {r['observed_outer_max_euclidean_violation_m']:.3f} | "
                     f"{format_number(r['one_step_velocity_vector_rmse_mps'],5)} | {format_number(r['one_step_yaw_wrapped_rmse_deg'],4)} | {format_number(r['solve_p95_ms'],1)} |")
    lines += ['', '## Verification and limits', '',
              'Configurations match after removing description/mu strategy and sorting condition lists. The physical XML/plant, communication, scenarios, '
              'state contract, target geometry, inner-loop predictor source and dependency lock match by hash. Communication NPZ arrays match bitwise. All runs retain 13-state predictions '
              'and current body-omega/yaw-reference initialization; applied commands match the first saved predicted controls.', '',
              'Model-related source differences are listed explicitly. Hash comparison does not prove line-level semantic equivalence. Graph-expansion '
              'and solver implementation details may differ across historical source snapshots; independent graph-equivalence evidence is needed for that claim.', '',
              'Solver timing is descriptive on a shared machine and may include a rejected final attempt. It is not a causal speed comparison: workloads, '
              'source graph representation, concurrent load and executed coverage can differ. Physics waits for optimization, so these results do not establish '
              'real-time feasibility or computation-delay robustness. Finite-matrix completion does not establish recursive feasibility or physical safety.', '',
              f"Monotone archive: `{roots['monotone']}`. Adaptive archive: `{roots['adaptive']}`.", '',
              'Outputs: `comparison.json/.csv/.md`, `runs.csv`, `completion.png/.pdf`, and `region-current-trajectories.png/.pdf`. '
              'The key trajectory figure never extends a stopped run and reports yaw prediction error at its target sample time.', '']
    (output/'comparison.md').write_text('\n'.join(lines))


def plot_results(output, runs, reports, loaded):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    conditions = list(itertools.product(CONTROLLERS, MODE_LABELS))
    compact = {'framing_fixed':'Fixed','framing_region':'Region','framing_region_area':'Area'}
    mode_label = {'current_state_cv':'CV','delayed_state_cv':'Delay','perfect_lookahead':'Oracle'}
    labels = [compact[c]+'\n'+mode_label[m] for c,m in conditions]
    fig,axes = plt.subplots(2,1,figsize=(12,6.6),layout='constrained')
    for row,route in enumerate(ROUTES):
        ax=axes[row]
        for j,strategy in enumerate(STRATEGIES):
            selected=[next(r for r in runs if (r['strategy'],r['route'],r['controller'],r['information_mode'])==(strategy,route,c,m)) for c,m in conditions]
            bars=ax.bar(np.arange(len(conditions))+(j-.5)*.36,[r['observed_duration_s'] for r in selected],.36,color=COLORS[strategy])
            for bar,r in zip(bars,selected):
                if not r['completed']:bar.set_hatch('//')
        duration=reports['adaptive',route]['config']['duration_s']
        ax.axhline(duration,color='#777777',ls=':',lw=.9)
        ax.set(xticks=np.arange(len(conditions)),xticklabels=labels,ylabel='Executed duration [s]',title=route.replace('_',' '),ylim=(0,duration*1.13))
        ax.grid(axis='y',alpha=.18);ax.set_axisbelow(True)
    handles=[Patch(facecolor=COLORS[s],label=s.title()+' barrier strategy') for s in STRATEGIES]
    handles.append(Patch(facecolor='white',edgecolor='#555555',hatch='//',label='Unsuccessful stop before requested duration'))
    fig.legend(handles=handles,loc='outside lower center',ncol=3,frameon=False,fontsize=9)
    fig.suptitle('Same inner-loop MPC: completion by IPOPT barrier strategy',fontsize=13)
    fig.savefig(output/'completion.png',dpi=180);fig.savefig(output/'completion.pdf');plt.close(fig)
    key=('team_route','framing_region','mujoco_rigid_body','current_state_cv')
    cfg=reports['adaptive',key[0]]['config'];dt,duration=cfg['dt'],cfg['duration_s']
    fig,axes=plt.subplots(3,1,figsize=(11,8),sharex=True,layout='constrained');coverage=[]
    for strategy in STRATEGIES:
        a=loaded[strategy,*key];steps=len(a['inputs']);time=np.arange(steps+1)*dt
        yaw=a['drone_predictions'][:,6,1]-a['drone'][1:,6];yaw=np.rad2deg(np.arctan2(np.sin(yaw),np.cos(yaw)))
        for ax,t,value in zip(axes,(time,time,time[1:]),(a['drone'][:,2],a['drone'][:,5],yaw)):
            ax.plot(t,value,color=COLORS[strategy],ls='--' if strategy=='monotone' else '-',lw=1.7)
            if steps*dt<duration:
                ax.axvline(steps*dt,color=COLORS[strategy],ls=':',lw=.9)
                if len(t):ax.plot(t[-1],value[-1],'x',color=COLORS[strategy],ms=7)
        coverage.append({'strategy':strategy,'executed_steps':steps,'observed_duration_s':steps*dt})
    axes[0].axhline(2.,color='#a35447',lw=.9);axes[0].set_ylabel('Actual world altitude [m]')
    axes[1].axhline(0.,color='#777777',lw=.8);axes[1].set_ylabel('Actual vertical speed [m/s]')
    axes[2].axhline(0.,color='#777777',lw=.8);axes[2].set_ylabel('One-step yaw error [deg]')
    axes[2].text(.015,.96,'Predicted minus next actual yaw; shown at target sample time',transform=axes[2].transAxes,va='top',fontsize=9)
    for ax in axes:ax.set_xlim(0,duration);ax.grid(alpha=.18);ax.margins(y=.15)
    axes[-1].set_xlabel('Simulation time [s]')
    handles=[Line2D([],[],color=COLORS[s],ls='--' if s=='monotone' else '-',label=s.title()+' barrier strategy') for s in STRATEGIES]
    handles.append(Line2D([],[],color='#555555',marker='x',ls=':',label='Unsuccessful stop / stop time'))
    fig.legend(handles=handles,loc='outside lower center',ncol=3,frameon=False,fontsize=9)
    fig.suptitle('Region objective / current-state CV / team route\nSame predictor; each solver strategy produces its own closed-loop trajectory',fontsize=12)
    fig.savefig(output/'region-current-trajectories.png',dpi=180);fig.savefig(output/'region-current-trajectories.pdf');plt.close(fig)
    return coverage


def summarize(monotone_root,adaptive_root):
    runs,pairs,reports,loaded,evidence,source_differences=load_study(monotone_root,adaptive_root)
    counts={strategy:{'runs':sum(r['strategy']==strategy for r in runs),'completed':sum(r['strategy']==strategy and r['completed'] for r in runs)} for strategy in STRATEGIES}
    coverage=plot_results(adaptive_root,runs,reports,loaded)
    record={'scope':'Same 13-state inner-loop MPC, matched monotone/adaptive IPOPT barrier-strategy study.',
            'counts':counts,'source_roots':{'monotone':str(monotone_root),'adaptive':str(adaptive_root)},'summary_files':evidence,
            'checks':{'complete_18_by_18_matrix':True,'matching_config_except_mu_strategy_and_condition_order':True,
                      'both_predictors_inner_loop_13state_5substeps':True,'strict_physical_communication_predictor_sources_identical':True,
                      'communication_arrays_bitwise_identical':True,'current_body_feedback_and_applied_controls_checked':True,
                      'reported_metrics_recomputed':True,'numerical_partial_runs_retained':True,'administrative_interruptions_rejected':True},
            'strict_source_files':list(SOLVER_STRICT_SOURCES),'other_source_differences':source_differences,
            'region_current_figure_coverage':coverage,'summary_script_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            'shared_helper_sha256':{name:hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest() for name in ('summarize_inner_loop_study.py','summarize_outer_feasibility.py')},
            'pairs':pairs,'runs':runs}
    (adaptive_root/'comparison.json').write_text(json.dumps(record,indent=2,allow_nan=False)+'\n')
    write_csv(adaptive_root/'comparison.csv',pairs);write_csv(adaptive_root/'runs.csv',runs)
    write_report(adaptive_root,record['source_roots'],runs,pairs,counts)
    print(json.dumps({'counts':counts,'pairs':len(pairs),'output':str(adaptive_root)}))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('adaptive_root',type=Path)
    parser.add_argument('--monotone',type=Path,default=ROOT/'results/inner-loop-20261208')
    args=parser.parse_args();summarize(args.monotone,args.adaptive_root)
