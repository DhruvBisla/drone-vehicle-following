"""Audit causal application alignment and compare committed-wait predictions to hard physics."""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
import run_tracking_experiment as runner
import audit_framing_results as framing
from audit_actual_margins import replay_margins,margin_summary
from drone_following.inner_loop_model import make_inner_loop_step
from drone_following.scenarios import car_trajectory
from drone_following.state import CarState


def state_errors(predicted, actual):
    """Position/velocity/body-rate vector error and SO(3) attitude error."""
    p,a=np.atleast_2d(predicted),np.atleast_2d(actual)
    angles=[]
    for x,y in zip(p,a):
        rp=framing.rotation_rpy(x[7],x[8],x[6]);ra=framing.rotation_rpy(y[7],y[8],y[6])
        angles.append(np.rad2deg(np.arccos(np.clip((np.trace(rp.T@ra)-1)/2,-1,1))))
    return np.column_stack([np.linalg.norm(p[:,:3]-a[:,:3],axis=1),
                            np.linalg.norm(p[:,3:6]-a[:,3:6],axis=1),angles,
                            np.linalg.norm(p[:,9:12]-a[:,9:12],axis=1),np.abs(p[:,12]-a[:,12])])


def error_summary(values):
    values=np.asarray(values).reshape(-1,5)
    return dict(samples=len(values),rms=np.sqrt(np.mean(values**2,axis=0)).tolist() if len(values) else None,
                maximum=np.max(values,axis=0).tolist() if len(values) else None,
                columns=['position_vector_m','velocity_vector_mps','attitude_SO3_deg','body_omega_vector_rad_s','yaw_reference_rad'])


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
    channel=runner.information_prediction(mode,n+delay,dt,cfg['communication'])
    original_channel=runner.information_prediction(mode,n,dt,cfg['communication'])
    forecasts=[];times=[]
    for k,logged in enumerate(communication):
        row=truth[k];source=CarState(k*dt,row[:3],row[3:6],row[6])
        pred,diag=channel.predict(k,source);old,old_diag=original_channel.predict(k,source)
        check.require(logged==diag==old_diag,f'Unchanged packet/RNG/delivery history{k}')
        values=np.array([runner.state_vector(s) for s in pred]);forecasts.append(values);times.append([s.timestamp for s in pred])
        check.close(values[:n+1],np.array([runner.state_vector(s) for s in old]),f'Original forecast prefix{k}')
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


def waiting_analysis(events,arrays,fine,cfg,directory,check):
    records=[];all_errors=[];application_errors=[];optimization_errors=[];block_actual=[];block_hold=[];timestamps=[];ids=[]
    dt=cfg['dt'];rotation=framing.rotation_rpy;mount=framing.optical_from_body(cfg['mpc']['cam_tilt_deg'])
    step=make_inner_loop_step(dt=dt/5,substeps=1,torque_smoothing_Nm=cfg['tracking_mpc']['inner_loop_torque_smoothing_Nm'])
    for e in events:
        pred=np.array(e['waiting_prediction_state13']);times=np.array(e['waiting_prediction_times_s']);indices=np.rint(times/.002).astype(int)
        check.require(indices[-1]<len(fine),'All pending intervals physically observed')
        actual=fine[indices];errors=state_errors(pred,actual)
        car_forecast=np.array(e['frozen_car_forecast']);car_times=np.array(e['frozen_car_forecast_times_s'])
        car=np.column_stack([np.interp(times,car_times,car_forecast[:,i]) for i in range(7)])
        depth=[]
        for x,c in zip(pred,car):depth.append((mount@rotation(x[7],x[8],x[6]).T@(c[:3]+[0,0,.75]-x[:3]))[2])
        margins={'altitude_m':margin_summary(pred[:,2]-2,times),
                 'speed_mps':margin_summary(cfg['tracking_mpc']['max_speed_mps']-np.linalg.norm(pred[:,3:6],axis=1),times),
                 'roll_pitch_deg':margin_summary(cfg['tracking_mpc']['max_tilt_deg']-np.rad2deg(np.abs(pred[:,7:9])).max(axis=1),times),
                 'center_depth_m':margin_summary(np.array(depth)-cfg['framing_mpc']['min_center_depth_m'],times)}
        rec=dict(decision_index=e['decision_index'],submit_step=e['step'],ready_step=e['ready_step'],accepted=e['solver']['accepted'],
                 prescribed_wait_s=(e['ready_step']-e['step'])*dt,predicted_wait_margins=margins,
                 waiting_error=error_summary(errors),application_error=error_summary(errors[-1:]))
        initial_error=state_errors(e['optimization_initial_state13'],actual[-1])[0]
        optimization_errors.append(initial_error)
        rec['optimization_initial_vs_actual_at_application_error']=initial_error.tolist()
        if e['ready_step']>e['step']:
            all_errors.extend(errors);application_errors.append(errors[-1]);timestamps.extend(times);ids.extend([e['decision_index']]*len(times))
        if e['solver']['accepted']:
            ai=int(np.flatnonzero(arrays['solve_steps']==e['step'])[0]);ready=e['ready_step']
            span=min(max(1,e['schedule_delay_steps']),len(arrays['inputs'])-ready,cfg['horizon'])
            held=np.array(e['optimization_initial_state13'])
            for _ in range(span*5):held=np.asarray(step(held,e['action'])).ravel()
            target=fine[round((ready+span)*dt/.002)]
            planned=arrays['drone_predictions'][ai,:,span]
            planned_error=state_errors(planned,target)[0];held_error=state_errors(held,target)[0]
            block_actual.append(planned_error);block_hold.append(held_error)
            rec.update(executed_block_steps=span,optimized_endpoint_error=planned_error.tolist(),held_input_endpoint_error=held_error.tolist(),planned_first_block_input_spread=e['planned_first_block_input_spread'])
        records.append(rec)
    np.savez_compressed(directory/'waiting-errors.npz',time_s=np.array(timestamps),decision_index=np.array(ids,dtype=int),errors=np.asarray(all_errors).reshape(-1,5),application_errors=np.asarray(application_errors).reshape(-1,5))
    # Classify actual 2 ms samples by execution events, not by prediction-grid samples.
    # A previous command can be executing while the next command is pending.
    with np.load(directory/'physics-audit.npz') as f:
        physical=dict(f)
    physical_times=physical['sample_time_s'];pending=np.zeros(len(physical_times),dtype=bool)
    for e in events:
        pending |= (physical_times>=e['step']*dt-1e-12)&(physical_times<e['ready_step']*dt-1e-12)
    first_apply=arrays['apply_steps'][0]*dt if len(arrays['apply_steps']) else np.inf
    before=physical_times<first_apply-1e-12
    categories={'initial_hold_before_first_apply':before,'pending_after_first_apply':pending&~before,'no_pending_after_first_apply':~pending&~before}
    values={'altitude_m':physical['altitude_m']-2,
            'speed_mps':cfg['tracking_mpc']['max_speed_mps']-physical['speed_mps'],
            'roll_pitch_deg':cfg['tracking_mpc']['max_tilt_deg']-physical['max_absolute_roll_pitch_deg'],
            'center_depth_m':physical['car_center_depth_m']-cfg['framing_mpc']['min_center_depth_m']}
    phase_margins={name:{key:margin_summary(v[mask],physical_times[mask]) for key,v in values.items()} if mask.any() else None for name,mask in categories.items()}
    return dict(records=records,all_nonzero_wait_error=error_summary(all_errors),application_error=error_summary(application_errors),
                optimization_initial_at_application_error=error_summary(optimization_errors),actual_2ms_phase_margins=phase_margins,
                optimized_first_block_endpoint_error=error_summary(block_actual),held_input_first_block_endpoint_error=error_summary(block_hold),
                scope='20ms predicted waiting margins are diagnostics, not enforced constraints. Errors use independent 2ms hard-plant replay. Actual margins cover the entire physical record separately; phase categories partition samples with ready boundaries assigned after availability, and pending-after-first-apply means an old command executes while the next result is pending. Overlapping/shared endpoint samples are not independent trials. No move blocking added; optimized-vs-held endpoint differences quantify the retained schedule mismatch. D endpoint errors intentionally compare its stale plan to physical application time, so they include stale initial-state error.')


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
    geometry=framing.compare_framing('framing_region',m,arrays,cfg,check)
    decision=dict(arrays);decision['inputs']=arrays['control_predictions'][:,:,0]
    decision['euler_rpy_rad']=np.array([[e['optimization_initial_state13'][i] for i in [7,8,6]] for e in accepted]).reshape(-1,3)
    constraints=framing.check_predicted_constraints('framing_region--mujoco_rigid_body--'+mode,decision,accepted,cfg,check)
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
    regression=None
    if delay==0:
        old=ROOT/'results/computation-delay-20261208'/mode/'delay-0/trajectory.npz'
        with np.load(old) as f:regression={k:bool(np.array_equal(arrays[k],f[k],equal_nan=True)) for k in f.files}
        check.require(all(regression.values()),'Shared zero-delay full arrays bitwise match A')
    return dict(directory=str(directory),metrics=m,checks=check.count,errors=check.errors,passed_data_integrity=not check.errors,
                geometry=geometry,predicted_constraints=constraints,same_model_recurrence=recurrence,
                actual_margins=margins,reintegration=reintegration,waiting_and_hold=waiting,zero_delay_bitwise_regression=regression,
                rejected_decisions=[e for e in events if not e['solver']['accepted']])


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('archive',type=Path);a=p.parse_args();root=a.archive
    protocol=json.loads((root/'protocol.json').read_text());rows=[]
    for f,h in protocol['source_sha256'].items():assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest()==h,f
    for f,h in protocol['baseline_data_sha256'].items():assert hashlib.sha256((ROOT/protocol['baseline_archive']/f).read_bytes()).hexdigest()==h,f
    for spec in protocol['rows']:
        cfg=dict(protocol['config']);cfg['information_modes']=[spec['mode']];directory=root/spec['path']
        manifest=json.loads((directory/'summary.json').read_text());assert manifest['protocol_sha256']==hashlib.sha256((root/'protocol.json').read_bytes()).hexdigest()
        r=audit_case(directory,cfg,spec['mode'],spec['delay_steps'],spec['arm']);r['spec']=spec;rows.append(r)
        print(f'Audited {spec["path"]}: {len(r["errors"])} errors',flush=True)
    assert len(rows)==18
    errors=[e for r in rows for e in r['errors']]
    report=dict(planned=18,recorded=18,completed=sum(r['metrics']['completed'] for r in rows),
                passed_data_integrity=not errors,checks=sum(r['checks'] for r in rows),errors=errors,
                applied_control_intervals=sum(r['metrics']['executed_steps'] for r in rows),rows=rows)
    (root/'audit.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='rows'}))
    if errors:raise SystemExit(1)


if __name__=='__main__':main()
