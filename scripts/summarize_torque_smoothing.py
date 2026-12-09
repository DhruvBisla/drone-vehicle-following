"""Compare hard and smoothed torque predictors on matched full 18-condition archives."""
import argparse
from copy import deepcopy
import hashlib
import itertools
import json
from pathlib import Path
import numpy as np
from summarize_inner_loop_study import STRICT_SOURCES, validate_arrays
from summarize_outer_feasibility import prefix_metrics, read_arrays
from summarize_solver_strategy import reject_administrative_evidence

ROOT=Path(__file__).resolve().parents[1]
CONTROLLERS=('framing_region','framing_fixed','framing_region_area')
MODES=('current_state_cv','delayed_state_cv','perfect_lookahead')
ROUTES=('team_route','smooth_lane_change')


def normalized(cfg):
    cfg=deepcopy(cfg);cfg.pop('description',None)
    cfg['tracking_mpc'].pop('inner_loop_torque_smoothing_Nm',None)
    for name in ('controllers','plants','information_modes'):cfg[name]=sorted(cfg[name])
    return cfg


def summarize(candidate,baseline):
    rows=[];completed={'baseline':0,'smooth_torque':0};attempts=0;recovered=0;primary_attempts=0;primary_failures=0
    for route in ROUTES:
        manifests=[json.loads((root/route/'summary.json').read_text()) for root in (baseline,candidate)]
        a,b=manifests
        assert all(m['config']['scenario']==route for m in manifests), 'Route/config mismatch'
        assert a['config']['tracking_mpc']['cold_restart_on_failure'] is True
        assert a['config']['tracking_mpc'].get('inner_loop_torque_smoothing_Nm',0.) == 0.
        assert b['config']['tracking_mpc']['inner_loop_torque_smoothing_Nm'] == .001
        assert b['config']['tracking_mpc']['solver_mu_strategy'] == 'adaptive'
        assert b['config']['tracking_mpc']['cold_restart_on_failure'] is True
        assert normalized(a['config'])==normalized(b['config']), 'Unexpected configuration change'
        assert b['config']['tracking_mpc']['prediction_model']=='inner_loop'
        for src in STRICT_SOURCES:
            assert a['source_sha256'][src]==b['source_sha256'][src],src
        assert set(a['source_sha256']) == set(b['source_sha256'])
        changed = {src for src in a['source_sha256'] if a['source_sha256'][src] != b['source_sha256'][src]}
        assert changed == {'src/drone_following/inner_loop_model.py',
                           'src/drone_following/tracking_mpc.py'}, changed
        maps=[]
        expected=set(itertools.product(CONTROLLERS,['mujoco_rigid_body'],MODES))
        for manifest in manifests:
            reject_administrative_evidence(manifest,route)
            results={tuple(r[k] for k in ('controller','plant','information_mode')):r for r in manifest['results']}
            assert len(manifest['results'])==9 and set(results)==expected,'Incomplete or duplicate matrix'
            maps.append(results)
        for mode in MODES:
            aa,bb=[read_arrays(root/route/f'communication--{mode}.npz') for root in (baseline,candidate)]
            assert set(aa)==set(bb) and all(np.array_equal(aa[k],bb[k],equal_nan=True) for k in aa)
        for key in sorted(expected):
            name='--'.join(key);arrays=[];logs=[]
            for root,manifest,mapping in zip((baseline,candidate),manifests,maps):
                arr=read_arrays(root/route/(name+'.npz'))
                log=json.loads((root/route/(name+'-diagnostics.json')).read_text())
                reject_administrative_evidence(log,name)
                validate_arrays(arr,log,manifest['config'],'inner_loop',mapping[key])
                arrays.append(arr);logs.append(log)
            k=min(len(arr['inputs']) for arr in arrays)
            assert np.array_equal(arrays[0]['car'][:k+1],arrays[1]['car'][:k+1])
            primary_attempts+=len(logs[1])
            primary_failures+=sum(bool(x['solver'].get('recovery')) or not x['solver']['accepted'] for x in logs[1])
            retries=[]
            for log in logs[1]:
                solver=log['solver'];rec=solver.get('recovery')
                if rec:
                    assert rec['kind']=='one_cold_restart' and rec['accepted']==solver['accepted']
                    assert rec['primary_failure']['accepted'] is False
                    assert log['step']<len(arrays[1]['inputs']) if rec['accepted'] else log['step']==len(arrays[1]['inputs'])
                    retries.append({'step':log['step'],'accepted':rec['accepted'],'total_solve_ms':solver['solve_ms']})
            attempts+=len(retries);recovered+=sum(r['accepted'] for r in retries)
            results=[m[key] for m in maps]
            for label,result in zip(completed,results):completed[label]+=int(result['completed'])
            rows.append(dict(route=route,controller=key[0],information=key[2],common_steps=k,
                             baseline_steps=results[0]['executed_steps'],candidate_steps=results[1]['executed_steps'],
                             common_quality=[prefix_metrics(arr,manifest['config'],k) for arr,manifest in zip(arrays,manifests)],
                             full_observed_metrics=results,retries=retries))
    record=dict(scope='Only predictor torque smoothing changes (epsilon 0.001 Nm). True plant retains hard saturation. 18 matched pairs; common-prefix quality and full observed coverage separate. Retried primary failures are not applied commands. No real-time or recursive-feasibility guarantee.',
                completion=completed,conditions_per_policy=18,changed_numerical_sources=sorted(changed),
                retry_attempts=attempts,successful_retries=recovered,
                failed_retries=attempts-recovered,primary_attempts=primary_attempts,primary_failures=primary_failures,
                total_nlp_attempts=primary_attempts+attempts,total_rejected_nlp_attempts=primary_failures+attempts-recovered,rows=rows,summary_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    (candidate/'comparison.json').write_text(json.dumps(record,indent=2,allow_nan=False)+'\n')
    lines=['# Full-matrix torque-smoothing comparison','',f"Complete: baseline {completed['baseline']}/18; smoothed predictor {completed['smooth_torque']}/18.",'',f'{attempts} retries: {recovered} accepted, {attempts-recovered} rejected. Counts include primary failures even when the final action is accepted. All original costs and bounds remain fixed.','', '| Route | Objective | Information | Before steps | After steps | Accepted / attempted retries |','|---|---|---|---:|---:|---:|']
    for r in rows:lines.append(f"| {r['route']} | {r['controller']} | {r['information']} | {r['baseline_steps']}/180 | {r['candidate_steps']}/180 | {sum(x['accepted'] for x in r['retries'])}/{len(r['retries'])} |")
    lines+=['','Per-pair common-duration geometry metrics and each policy\'s full-coverage metrics are in `comparison.json`. Soft-outer violations remain distinct from completion. Solver time includes both attempts and physics waits for optimization. Both configurations retain the same single-cold-retry policy. The accurately modeled inner loop remains the research mainline; the lag model is regression/reference only.','', 'Protocol checks require all 18 conditions on both sides, identical configuration except predictor smoothing and description, unchanged physical/communication source hashes, identical communication arrays and current-state feedback alignment. Source snapshots retain implementation differences.']
    (candidate/'comparison.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps({k:record[k] for k in ['completion','retry_attempts','successful_retries','failed_retries']}))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('candidate',type=Path)
    p.add_argument('--baseline',type=Path,default=ROOT/'results/cold-restart-matrix-20261208')
    args=p.parse_args();summarize(args.candidate,args.baseline)
