"""Independent set-objective audit with application-aligned timing and blocks."""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'))
import audit_framing_results as framing
from audit_actual_margins import replay_margins
from audit_application_alignment import waiting_analysis
from audit_schedule_blocking import check_blocks
from audit_forecast_delay import check_timing
from audit_set_objective import audit_costs_and_stage_slacks
from run_set_delay import verify
from run_set_objective_study import windows


def check_relative_refs(arrays,events,cfg,check):
    errors=[]
    for i,e in enumerate(e for e in events if e['solver']['accepted']):
        car=arrays['car_predictions'][i];times=np.asarray(e['car_plan_times_s']);d=e['solver'];X=arrays['drone_predictions'][i].T
        rate=e['communication']['source_estimated_yaw_rate_rad_s']
        center=car[:,:3]+[0.,0.,cfg['framing_mpc']['target_height_m']]
        residual=X[:,3:6]-car[:,3:6]-rate*np.cross([0.,0.,1.],X[:,:3]-center)
        check.require(d['relative_velocity_regularizer'],'Shared relative-rate objective active')
        check.close(d['relative_velocity_times_s'],times,'All relative-rate timestamps are application-aligned')
        check.close(d['relative_forecast_velocity_mps'],car[:,3:6],'Application forecast velocity')
        check.close(d['relative_forecast_yaw_rate_rad_s'],np.full(len(times),rate),'Same submitted-packet rate including terminal',atol=1e-11)
        check.close(d['prediction_relative_velocity_residual_mps'],residual,'Independent application-relative velocity residual',atol=1e-10)
        errors.append(np.linalg.norm(car[-1,:3]-arrays['future_car_truth'][i,-1,:3]))
    r=arrays['framing_relative_position'];check.close(arrays['selected_bearing_rad'],np.arctan2(r[:,1],-r[:,0]),'Selected bearing descriptive only')
    return dict(accepted_plans=len(errors),car_endpoint_error_rms_m=float(np.sqrt(np.mean(np.array(errors)**2))) if errors else None,scope='Car endpoint evaluated atsubmit+2.2s;truth evaluation only. No fixedpoint ranking. Not comparable as purelatency against0ms2s endpoints.')


def audit_case(directory,cfg,mode,delay,arm):
    with np.load(directory/'trajectory.npz') as f:arrays=dict(f)
    events=json.loads((directory/'decisions.json').read_text());comm=json.loads((directory/'communication.json').read_text())
    manifest=json.loads((directory/'summary.json').read_text());m=manifest['results'][0];check=framing.base.Check()
    check.require(manifest['config']==cfg,'Frozen configuration');framing.base.source_audit(manifest,check)
    accepted=check_timing(arrays,events,comm,cfg,delay,"causal_ctrv",arm,check)
    check.require(m['completed']==(len(arrays['inputs'])==round(cfg['duration_s']/cfg['dt'])),'Faithful completion')
    check.require(m['executed_steps']==len(arrays['inputs']) and m['applied_updates']==len(accepted),'Physical/update counts')
    check.require(m['schedule_delay_steps']==delay and m['arm']==arm,'Treatment labels')
    for e in accepted:
        check.require(e['solver']['return_status'] in ('Solve_Succeeded','Solved_To_Acceptable_Level'),'Accepted solver status')
        check.require(e['solver']['max_constraint_residual']<=cfg['constraint_tolerance'],'Accepted NLP residual')
    for key,value in framing.base.recompute_metrics(arrays,cfg).items():
        if value is None:check.require(m[key] is None,key+' None')
        else:check.close(m[key],value,'Actual '+key)
    geometry=framing.compare_framing('framing_'+mode,m,arrays,cfg,check)
    decision=dict(arrays);decision['inputs']=arrays['control_predictions'][:,:,0]
    decision['euler_rpy_rad']=np.array([[e['optimization_initial_state13'][i] for i in [7,8,6]] for e in accepted]).reshape(-1,3)
    constraints=framing.check_predicted_constraints('framing_'+mode+'--mujoco_rigid_body--causal_ctrv',decision,accepted,cfg,check)
    recurrence=framing.check_same_model_dynamics('plans',decision,cfg,check)
    X=arrays['drone_predictions'][:,:,1:];U=arrays['control_predictions'];tol=cfg['constraint_tolerance']
    check.require(np.all(X[:,2]>=2-tol),'Predicted altitude')
    check.require(np.all(np.sum(X[:,3:6]**2,axis=1)<=15**2+tol),'Predicted speed')
    check.require(np.all(np.abs(X[:,7:9])<=np.deg2rad(35)+tol),'Predicted attitude')
    check.require(np.all(np.abs(U[:,:3])<=6+tol) and np.all(np.abs(U[:,3])<=2+tol),'Future command limits')
    force=U[:,:3]+np.array([0,0,9.81])[None,:,None]
    check.require(np.all(np.sum(force**2,axis=1)<=625+tol),'Future thrust norm')
    check.require(np.all(np.sum(force[:,:2]**2,axis=1)<=(force[:,2]*np.tan(np.deg2rad(35)))**2+tol),'Future force cone')
    reintegration=framing.base.reintegrate(m,arrays,cfg,check);fine=[]
    margins=replay_margins(arrays,cfg,check,directory/'physics-audit.npz',state13_samples=fine)
    waiting=waiting_analysis(events,arrays,np.asarray(fine),cfg,directory,check)
    waiting['scope']='20ms waiting predictions are diagnostics,not enforced constraints. Errors andactual phase margins use fresh2ms hard-plant replay. q2 blocking is present and checked independently; optimized/held first-block predictions shouldagree. No continuous safety or realtime claim.'
    block=check_blocks(arrays,events,delay,cfg,check)
    relative=check_relative_refs(arrays,events,cfg,check)
    costs=audit_costs_and_stage_slacks(arrays,events,cfg,mode,check)
    check.require(windows(arrays,cfg)==m["set_objective_windows"],"Saved primary windows")
    check.require(m['information_mode']=='causal_ctrv' and m['controller']=='framing_'+mode,'Correct effective labels')
    check.require(m['input_block_steps']==delay and m['input_blocks']==block['blocks'],'Declared block/tail matches')
    return dict(directory=str(directory),metrics=m,checks=check.count,errors=check.errors,passed_data_integrity=not check.errors,
                geometry=geometry,predicted_constraints=constraints,same_model_recurrence=recurrence,
                actual_margins=margins,reintegration=reintegration,waiting_and_hold=waiting,blocks=block,relative_reference_audit=relative,objective_audit=costs,
                rejected_decisions=[e for e in events if not e['solver']['accepted']])


def main():
    p=argparse.ArgumentParser();p.add_argument('archive',type=Path);root=p.parse_args().archive;protocol=json.loads((root/'protocol.json').read_text());verify(protocol);rows=[]
    for spec in protocol['rows']:
        directory=root/spec['path'];manifest=json.loads((directory/'summary.json').read_text())
        assert manifest['study_source_sha256']==protocol['source_sha256'] and manifest['protocol_sha256']==hashlib.sha256((root/'protocol.json').read_bytes()).hexdigest()
        assert manifest['effective_forecast_settings']==protocol['effective_forecast_settings']
        r=audit_case(directory,spec['config'],spec['mode'],spec['delay_steps'],spec['arm']);r['spec']=spec;rows.append(r)
        (directory/'case-audit.json').write_text(json.dumps(r,indent=2,allow_nan=False)+'\n');print(spec['path'],len(r['errors']),'errors',flush=True)
    errors=[e for r in rows for e in r['errors']];result=dict(planned=4,recorded=len(rows),completed=sum(r['metrics']['completed'] for r in rows),checks=sum(r['checks'] for r in rows),passed_data_integrity=not errors,errors=errors,physical_intervals=sum(r['metrics']['executed_steps'] for r in rows),rows=rows)
    verify(protocol);(root/'audit.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='rows'}))
    if errors:raise SystemExit(1)


if __name__=='__main__':main()
