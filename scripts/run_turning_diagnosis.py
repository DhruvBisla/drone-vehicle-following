"""Forecast-only diagnosis and gated causal repair of steady turning shots."""
import argparse,hashlib,json,shutil
from datetime import datetime,timezone
from pathlib import Path
import numpy as np
import run_tracking_experiment as base
from run_pattern_study import controller_for,evaluate_pattern,ShotSchedule
from forecast_execution import simulate
from drone_following.communication import V2VChannel
from drone_following.scenarios import car_trajectory
from drone_following.state import CarState
ROOT=Path(__file__).resolve().parents[1]
MODES=['oracle','causal_ctrv'];SHOTS=['rear','left','right']


class OracleChannel:
    """Explicitly noncausal diagnostic: complete true route supplied only here."""
    def __init__(self,truth,horizon,dt):
        self.truth=np.asarray(truth).copy();self.n=horizon;self.dt=dt;self.last=-1

    def predict(self,k,current):
        if k!=self.last+1 or abs(current.timestamp-k*self.dt)>1e-9:raise ValueError('Consecutive oracle timestamps required')
        if not np.array_equal(base.state_vector(current),self.truth[k]):raise ValueError('Oracle route/current state mismatch')
        self.last=k
        prediction=tuple(CarState((k+j)*self.dt,row[:3],row[3:6],row[6]) for j,row in enumerate(self.truth[k:k+self.n+1]))
        return prediction,dict(mode='oracle',oracle=True,age_s=0.,source_timestamp_s=k*self.dt,received_at_s=k*self.dt,
                               bootstrap=k==0,scope='True future diagnostic, not implementable vehicle information')


def causal_channel(n,dt):
    # Every source state is immediately delivered, as in the old current-CV
    # baseline. Therefore both headings used by the existing transmitter's
    # two-sample estimator are also received history. Bootstrap rate is zero.
    return V2VChannel('shared_ctrv',n,dt,delay_steps=0,publish_every_steps=1,
                      drop_probability=0.,seed=0,prediction_steps=n)


def prepare(output):
    old=ROOT/'results/following-patterns-20261208';p=json.loads((old/'protocol.json').read_text());audit=json.loads((old/'audit.json').read_text())
    assert audit['completed']==10 and audit['passed_data_integrity'];output.mkdir(parents=True,exist_ok=False)
    rows=[]
    for mode in MODES:
        for name in SHOTS:
            original=next(r for r in p['rows'] if r['route']=='constant_radius_turn' and r['shot']==name)
            rows.append(dict(mode=mode,shot=name,path=f'{mode}/{name}',config=original['config'],schedule=original['schedule'],baseline_path=original['path']))
    sources=dict(p['source_sha256'])
    for f in ['scripts/forecast_execution.py','scripts/run_turning_diagnosis.py']:sources[f]=hashlib.sha256((ROOT/f).read_bytes()).hexdigest()
    old_hash={}
    for row in rows[:3]:
        for name in ['summary.json','decisions.json','communication.json','trajectory.npz']:
            f=old/row['baseline_path']/name;old_hash[str(f.relative_to(ROOT))]=hashlib.sha256(f.read_bytes()).hexdigest()
    protocol=dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),maximum_new_conditions=6,rows=rows,source_sha256=sources,baseline_data_sha256=old_hash,
                  baseline_archive=str(old.relative_to(ROOT)),
                  freeze='Same exact initial conditions,drone predictor/physical plant,100ms fixed objective/weights/bounds,camera,steady pattern,18s and zero computation latency. Only full vehicle forecast changes coherently:positions,velocities,headings and therefore corners/reference transport.',
                  oracle='Three steady true-future diagnostic records. Not a deployable repair; no future state exposed in causal mode.',
                  causal='Existing causal shared-CTRV integrator. Both current and previous states are immediately received every100ms,zero delay/loss; turn rate comes only from wrapped heading difference divided by elapsed timestamps. First estimate0, no known route/radius/omega parameters. Current measured velocity rotates consistently with predicted heading.',
                  gates={'oracle_to_causal':'All3 oracle complete and post12..18s bearing RMS<=25% of matching currentCV baseline (>=75% reduction); otherwise stop and diagnose costs/kinematics.',
                         'rear_to_sides':'Causal rear completes with post bearing RMS<=25% of CV and no worse sampled2ms hard-state violation than oracle rear; only then execute causal left/right.'},
                  scope='Read-only kinematic/cost diagnostics first, then at most6 matched new records; no weights or solver tuning, no extra route/delay sweep. All first failures/negative outcomes retained. Conditional cases not executed are reported as unrun, not failures.')
    for f in sources:
        dest=output/'source_snapshot'/f;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/f,dest)
    (output/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')


def verify(p):
    for f,h in {**p['source_sha256'],**p['baseline_data_sha256']}.items():assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest()==h,f


def gate(root,p,mode,shot):
    evidence={}
    if mode=='causal_ctrv':
        for name in SHOTS:
            f=root/'oracle'/name/'summary.json'
            if not f.exists():raise ValueError('Complete and review all oracle records first')
            audit_file=root/'oracle'/name/'case-audit.json'
            if not audit_file.exists() or not json.loads(audit_file.read_text())['passed_data_integrity']:
                raise ValueError('Independent oracle audit must pass before causal runs')
            m=json.loads(f.read_text())['results'][0];old=ROOT/p['baseline_archive']/'constant_radius_turn'/name/'summary.json'
            baseline=json.loads(old.read_text())['results'][0]['pattern_metrics']['windows']['post']['bearing_rmse_deg']
            passed=m['completed'] and m['pattern_metrics']['windows']['post']['bearing_rmse_deg']<=.25*baseline
            evidence['oracle_'+name]=dict(passed=passed,post_bearing_rmse_deg=m['pattern_metrics']['windows']['post']['bearing_rmse_deg'],baseline=baseline)
            if not passed:raise ValueError('Oracle gate failed; preserve results and diagnose without causal expansion')
        if shot!='rear':
            f=root/'causal_ctrv/rear/case-audit.json'
            if not f.exists():raise ValueError('Audit causal rear before side expansion')
            r=json.loads(f.read_text());old=json.loads((ROOT/p['baseline_archive']/'constant_radius_turn/rear/summary.json').read_text())['results'][0]
            oracle=json.loads((root/'oracle/rear/case-audit.json').read_text())
            no_worse=all(r['actual_margins'][key]['maximum_violation']<=oracle['actual_margins'][key]['maximum_violation']+1e-9 for key in ['actual_altitude_margin_m','actual_speed_margin_mps','actual_roll_pitch_margin_deg','actual_center_depth_margin_m'])
            passed=r['passed_data_integrity'] and r['metrics']['completed'] and r['metrics']['pattern_metrics']['windows']['post']['bearing_rmse_deg']<=.25*old['pattern_metrics']['windows']['post']['bearing_rmse_deg'] and no_worse
            evidence['causal_rear_audited']=dict(passed=passed,no_worse_actual_bound_violation=no_worse)
            if not passed:raise ValueError('Causal rear gate failed; do not expand')
    return evidence


def execute(root,mode,shot):
    p=json.loads((root/'protocol.json').read_text());verify(p);gates=gate(root,p,mode,shot)
    row=next(r for r in p['rows'] if r['mode']==mode and r['shot']==shot);cfg=row['config'];out=root/row['path'];out.mkdir(parents=True,exist_ok=False)
    num=round(cfg['duration_s']/cfg['dt']);truth=car_trajectory(num+cfg['horizon']+1,cfg['dt'],cfg['scenario'])
    channel=OracleChannel(truth,cfg['horizon'],cfg['dt']) if mode=='oracle' else causal_channel(cfg['horizon'],cfg['dt'])
    schedule=ShotSchedule(**row['schedule']);m,events,a,comm=simulate(cfg,'current_state_cv',0,controller_for(cfg,schedule),'B',forecast_channel=channel)
    m.update(controller='framing_fixed',information_mode=mode,pattern=shot,pattern_metrics=evaluate_pattern(a,cfg,schedule),forecast_scope=p[mode if mode=='oracle' else 'causal'])
    report=base.manifest(cfg);report.update(results=[m],study_source_sha256=p['source_sha256'],protocol_sha256=hashlib.sha256((root/'protocol.json').read_bytes()).hexdigest(),gate_evidence=gates)
    np.savez_compressed(out/'trajectory.npz',**a)
    for name,value in [('summary',report),('decisions',events),('communication',comm)]: (out/f'{name}.json').write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
    verify(p);print(mode,shot,m['executed_steps'],'post bearing',m['pattern_metrics']['windows']['post']['bearing_rmse_deg'],flush=True)
    return 0 if m['completed'] else 2


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);parser.add_argument('--prepare',action='store_true');parser.add_argument('--mode',choices=MODES);parser.add_argument('--shot',choices=SHOTS);a=parser.parse_args()
    if a.prepare:prepare(a.output)
    elif a.mode and a.shot:raise SystemExit(execute(a.output,a.mode,a.shot))
    else:parser.error('Choose prepare or mode/shot')
