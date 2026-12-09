"""Independent forecast/timing/pattern/blocks audit for the200ms combination.

Timing checks isolated from the frozen alignment audit; forecast rebuilt from
received observations. Reuse unchanged physical replay and wait-error analysis.
"""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'))
import audit_framing_results as framing
from audit_actual_margins import replay_margins
from audit_application_alignment import waiting_analysis
from audit_schedule_blocking import check_blocks
from audit_forecast_transfer import causal_forecast
from drone_following.inner_loop_model import make_inner_loop_step
from drone_following.scenarios import car_trajectory
from run_forecast_delay import verify
from run_pattern_study import evaluate_pattern,ShotSchedule,reference_geometry


def check_timing(arrays,events,communication,cfg,delay,mode,arm,check):
    steps=len(arrays['inputs']);dt=cfg['dt'];n=cfg['horizon'];num=round(cfg['duration_s']/dt)
    latency=0 if arm=='C' else delay;period=max(1,delay)
    accepted=[e for e in events if e['solver']['accepted']];failed=[e for e in events if not e['solver']['accepted']]
    check.require(len(failed)<=1 and (not failed or failed[0] is events[-1]),'Only final job may reject')
    schedule=list(range(delay,num,period))
    theoretical_submit=schedule if arm=='C' else [k-delay for k in schedule]
    if failed:
        check.require(failed[0]['ready_step']==steps and steps<num,'Stop at rejected result availability')
        theoretical_submit=[k for k in theoretical_submit if k<=failed[0]['step']]
    else:check.require(steps==num,'No rejection requires full physical duration')
    check.require([e['step'] for e in events]==theoretical_submit,'Absolute-time submission schedule')
    check.close(arrays['apply_steps'],[e['step']+latency for e in accepted],'Theoretical shared application schedule')
    check.require(all(k in schedule for k in arrays['apply_steps']),'No extra tail or bootstrap update')
    check.close(arrays['solve_steps'],[e['step'] for e in accepted],'Accepted submission indices')
    check.require(len(communication)==steps+bool(failed),'Poll communication throughout waiting')
    truth=car_trajectory(num+n+delay+1,dt,cfg['scenario']);check.close(arrays['car'],truth[:steps+1],'Fixed physical car route')
    forecasts=[];times=[]
    for k,logged in enumerate(communication):
        current=truth[k];previous=truth[k-1] if k else None
        rate=0. if previous is None else float(np.angle(np.exp(1j*(current[6]-previous[6])))/dt)
        if mode=='current_cv':
            values=np.tile(current,(n+delay+1,1));values[:,:3]+=np.arange(n+delay+1)[:,None]*dt*current[3:6]
        else:
            values,_=causal_forecast(current,previous,n+delay,dt)
        check.require(logged['mode']==('state_cv' if mode=='current_cv' else 'shared_ctrv'),'Effective forecast model')
        check.require(logged['delay_steps']==0 and logged['drop_probability']==0 and logged['publish_every_steps']==1,'Effective communication settings')
        check.require(logged['received_count']==k+1 and logged['pending_count']==0 and logged['delivered_this_step']==1,'Poll and receive every100ms even pending')
        check.close(logged['age_s'],0,'Current received source');check.close(logged['source_timestamp_s'],k*dt,'Source timestamp');check.close(logged['received_at_s'],k*dt,'Arrival timestamp')
        check.close(logged['source_estimated_yaw_rate_rad_s'],rate,'Only two received headings estimate rate',atol=1e-11)
        forecasts.append(values);times.append((k+np.arange(n+delay+1))*dt)
    fine_step=make_inner_loop_step(dt=dt/5,substeps=1,torque_smoothing_Nm=cfg['tracking_mpc']['inner_loop_torque_smoothing_Nm'])
    previous_origin=None
    for i,e in enumerate(events):
        start=e['step'];ready=start+latency;origin=ready if arm=='B' else start
        check.require(e['decision_index']==i and e['ready_step']==ready and e['plan_origin_step']==origin,f'Event origins{i}')
        actual=np.r_[arrays['drone'][start],arrays['euler_rpy_rad'][start,:2],arrays['angular_velocity_body_rad_s'][start],arrays['yaw_reference_rad'][start]]
        check.close(e['feedback_state'],actual[:7],f'Current source state{i}')
        check.close(e['feedback_attitude_rpy'],arrays['euler_rpy_rad'][start],f'Current source attitude{i}')
        check.close(e['feedback_body_omega'],actual[9:12],f'Current source omega{i}')
        check.close(e['feedback_yaw_reference'],actual[12],f'Current yaw memory{i}')
        check.require(e['communication']==communication[start],f'Frozen submission message{i}')
        check.close(e['frozen_car_forecast'],forecasts[start],f'Frozen forecast{i}')
        check.close(e['frozen_car_forecast_times_s'],times[start],f'Frozen forecast timestamps{i}')
        offset=delay if arm=='B' else 0
        check.close(e['car_plan_times_s'],times[start][offset:offset+n+1],f'Plan timestamps{i}')
        preceding=[p for p in events[:i] if p['solver']['accepted'] and p['applied_step']<=start]
        held=np.array(preceding[-1]['action']) if preceding else np.zeros(4)
        check.close(e['held_input'],held,f'Committed actuator input{i}')
        check.close(e['slew_reference_input'],held,f'Slew references applied input, not pending candidate{i}')
        wait=[actual]
        for _ in range(latency*5):wait.append(np.asarray(fine_step(wait[-1],held)).ravel())
        wait=np.array(wait)
        check.close(e['waiting_prediction_state13'],wait,f'Causal held-input propagation{i}',atol=1e-10)
        check.close(e['waiting_prediction_times_s'],start*dt+np.arange(len(wait))*dt/5,f'Waiting times{i}')
        optimization=wait[-1] if arm=='B' else actual
        check.close(e['optimization_initial_state13'],optimization,f'Optimization initial state{i}')
        q=None if previous_origin is None else origin-previous_origin
        check.require(e['previous_plan_origin_step']==previous_origin and e['warm_total_shift_stages']==q,f'Physical warm origin{i}')
        check.require(e['warm_pre_shift_stages']==(0 if q is None else q-1),f'External warm shift exactly once{i}')
        if e['solver']['accepted']:
            check.require(e['applied_step']==ready,f'No early application{i}');previous_origin=origin
        else:check.require(e['action'] is None and e['applied_step'] is None,'Never execute rejected input')
    for i,e in enumerate(accepted):
        check.close(arrays['drone_predictions'][i,:,0],e['optimization_initial_state13'],f'NLP initialized at declared plan origin{i}',atol=cfg['constraint_tolerance'])
        off=delay if arm=='B' else 0
        check.close(arrays['car_predictions'][i],forecasts[e['step']][off:off+n+1],f'No waiting messages in submitted NLP{i}')
        check.close(arrays['plan_origin_steps'][i],e['plan_origin_step'],f'Prediction time index{i}')
        check.close(arrays['future_car_truth'][i],truth[e['plan_origin_step']:e['plan_origin_step']+n+1],f'Evaluation truth at plan time{i}')
        check.close(arrays['control_predictions'][i],e['solver']['prediction_inputs'],f'Saved control plan{i}')
        check.close(arrays['control_predictions'][i,:,0],e['action'],f'First optimized input{i}')
        u=np.array(e['action']);X=arrays['drone_predictions'][i];U=arrays['control_predictions'][i];block=min(period,n)
        held=np.array(e['optimization_initial_state13'])
        for _ in range(block*5):held=np.asarray(fine_step(held,u)).ravel()
        check.close(e['held_first_block_state13'],held,f'Known hold mismatch diagnostic{i}',atol=1e-10)
        check.close(e['hold_vs_plan_state13_difference'],held-X[:,block],f'Hold vs optimized state{i}',atol=1e-10)
        check.close(e['planned_first_block_input_spread'],np.linalg.norm(U[:,:block]-U[:,:1],axis=0).max(),f'Unblocked plan input spread{i}')
    for k in range(steps):
        available=[e for e in accepted if e['applied_step']<=k];e=available[-1] if available else None
        check.close(arrays['inputs'][k],np.zeros(4) if e is None else e['action'],f'Physical held input{k}')
        check.require(arrays['command_origin_decision'][k]==(-1 if e is None else e['decision_index']),f'Command provenance{k}')
        if e is None:check.require(np.isnan(arrays['active_drone_state_age_s'][k]) and np.isnan(arrays['active_car_message_age_s'][k]),'Initial hold has no observation')
        else:
            age=(k-e['step'])*dt
            check.close(arrays['active_drone_state_age_s'][k],age,f'Actual feedback age{k}')
            check.close(arrays['active_car_message_age_s'][k],e['communication']['age_s']+age,f'Actual vehicle message age{k}')
    return accepted



def check_pattern_refs(arrays,events,cfg,check):
    geom=reference_geometry(cfg);rho=geom['rho'];height=geom['height']+geom['center_height'];errors=[]
    accepted=[e for e in events if e['solver']['accepted']]
    for i,e in enumerate(accepted):
        forecast=arrays['car_predictions'][i];times=np.array(e['car_plan_times_s']);psi=forecast[:,6]
        omega=np.gradient(np.unwrap(psi),times)
        if np.all(psi==psi[0]):omega=np.zeros_like(psi)
        p=forecast[:,:3]+np.column_stack([-rho*np.cos(psi),-rho*np.sin(psi),np.full(len(psi),height)])
        v=forecast[:,3:6]+np.column_stack([rho*omega*np.sin(psi),-rho*omega*np.cos(psi),np.zeros(len(psi))])
        r=e['solver']['pattern_reference'];check.close(r['position'],p,'Application-relative pattern position',atol=1e-10);check.close(r['velocity'],v,'Coherent application transport velocity',atol=1e-10)
        check.close(r['car_yaw_rate'],omega,'Reference uses only frozen forecast headings',atol=1e-10)
        check.close(e['solver']['pattern_reference_times_s'],times,'Absolute application reference timestamps')
        check.require(e['solver']['shot_schedule']==ShotSchedule().to_dict(),'Fixed rear shot')
        truth=arrays['future_car_truth'][i];tp=truth[:,:3]+np.column_stack([-rho*np.cos(truth[:,6]),-rho*np.sin(truth[:,6]),np.full(len(psi),height)])
        errors.append([np.linalg.norm(forecast[-1,:3]-truth[-1,:3]),np.linalg.norm(p[-1]-tp[-1])])
    relative=arrays['framing_relative_position'];beta=np.arctan2(relative[:,1],-relative[:,0]);check.close(arrays['pattern_bearing_error_rad'],np.angle(np.exp(1j*beta)),'Actual rear bearing independent of forecast')
    values=np.array(errors).reshape(-1,2)
    return dict(accepted_plans=len(accepted),endpoint_error_columns=['car_position_m','shot_position_m'],endpoint_rmse=np.sqrt(np.mean(values**2,axis=0)).tolist() if len(values) else None,scope='Error evaluated atsubmit+2.2s relative totrue application-origin horizon;not comparable as purelatency to0ms2s endpoint.')


def audit_case(directory,cfg,mode,delay,arm):
    with np.load(directory/'trajectory.npz') as f:arrays=dict(f)
    events=json.loads((directory/'decisions.json').read_text());comm=json.loads((directory/'communication.json').read_text())
    manifest=json.loads((directory/'summary.json').read_text());m=manifest['results'][0];check=framing.base.Check()
    check.require(manifest['config']==cfg,'Frozen configuration');framing.base.source_audit(manifest,check)
    accepted=check_timing(arrays,events,comm,cfg,delay,mode,arm,check)
    check.require(m['completed']==(len(arrays['inputs'])==round(cfg['duration_s']/cfg['dt'])),'Faithful completion')
    check.require(m['executed_steps']==len(arrays['inputs']) and m['applied_updates']==len(accepted),'Physical/update counts')
    check.require(m['schedule_delay_steps']==delay and m['arm']==arm,'Treatment labels')
    for e in accepted:
        check.require(e['solver']['return_status'] in ('Solve_Succeeded','Solved_To_Acceptable_Level'),'Accepted solver status')
        check.require(e['solver']['max_constraint_residual']<=cfg['constraint_tolerance'],'Accepted NLP residual')
    for key,value in framing.base.recompute_metrics(arrays,cfg).items():
        if value is None:check.require(m[key] is None,key+' None')
        else:check.close(m[key],value,'Actual '+key)
    geometry=framing.compare_framing('framing_fixed',m,arrays,cfg,check)
    decision=dict(arrays);decision['inputs']=arrays['control_predictions'][:,:,0]
    decision['euler_rpy_rad']=np.array([[e['optimization_initial_state13'][i] for i in [7,8,6]] for e in accepted]).reshape(-1,3)
    constraints=framing.check_predicted_constraints('framing_fixed--mujoco_rigid_body--'+mode,decision,accepted,cfg,check)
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
    pattern=check_pattern_refs(arrays,events,cfg,check)
    check.require(m['information_mode']==mode and m['controller']=='framing_fixed','Correct effective labels')
    check.require(m['input_block_steps']==delay and m['input_blocks']==block['blocks'],'Declared block/tail matches')
    regression=None
    if delay==0:
        old=ROOT/'results/computation-delay-20261208'/mode/'delay-0/trajectory.npz'
        with np.load(old) as f:regression={k:bool(np.array_equal(arrays[k],f[k],equal_nan=True)) for k in f.files}
        check.require(all(regression.values()),'Shared zero-delay full arrays bitwise match A')
    return dict(directory=str(directory),metrics=m,checks=check.count,errors=check.errors,passed_data_integrity=not check.errors,
                geometry=geometry,predicted_constraints=constraints,same_model_recurrence=recurrence,
                actual_margins=margins,reintegration=reintegration,waiting_and_hold=waiting,blocks=block,pattern_reference_audit=pattern,zero_delay_bitwise_regression=regression,
                rejected_decisions=[e for e in events if not e['solver']['accepted']])



def main():
    p=argparse.ArgumentParser();p.add_argument('archive',type=Path);root=p.parse_args().archive;protocol=json.loads((root/'protocol.json').read_text());verify(protocol);rows=[]
    for spec in protocol['rows']:
        directory=root/spec['path'];manifest=json.loads((directory/'summary.json').read_text())
        assert manifest['study_source_sha256']==protocol['source_sha256'] and manifest['protocol_sha256']==hashlib.sha256((root/'protocol.json').read_bytes()).hexdigest()
        assert manifest['effective_forecast_settings']==protocol['effective_forecast_settings']
        r=audit_case(directory,spec['config'],spec['mode'],spec['delay_steps'],spec['arm'])
        with np.load(directory/'trajectory.npz') as f:arrays=dict(f)
        assert evaluate_pattern(arrays,spec['config'],ShotSchedule())==r['metrics']['pattern_metrics']
        r['spec']=spec;rows.append(r);(directory/'case-audit.json').write_text(json.dumps(r,indent=2,allow_nan=False)+'\n');print(spec['path'],len(r['errors']),'errors',flush=True)
    errors=[e for r in rows for e in r['errors']];result=dict(planned=4,recorded=len(rows),completed=sum(r['metrics']['completed'] for r in rows),checks=sum(r['checks'] for r in rows),passed_data_integrity=not errors,errors=errors,physical_intervals=sum(r['metrics']['executed_steps'] for r in rows),rows=rows)
    verify(protocol);(root/'audit.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='rows'}))
    if errors:raise SystemExit(1)


if __name__=='__main__':main()
