"""Independent causal/timing/objective audit plus fresh 2ms MuJoCo replay."""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
import audit_framing_results as framing
from audit_actual_margins import replay_margins
from audit_forecast_transfer import causal_forecast
from set_objective_cost import components
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'))
from run_set_objective_study import verify,windows
from drone_following.scenarios import car_trajectory

def audit_forecast_and_relative(a,events,comm,cfg,check):
    mode="causal_ctrv"
    dt,n=cfg['dt'],cfg['horizon'];steps=len(a['inputs']);num=round(cfg['duration_s']/dt);truth=car_trajectory(num+n+1,dt,cfg['scenario'])
    accepted=[e for e in events if e['solver']['accepted']];rejected=[e for e in events if not e['solver']['accepted']]
    check.require(len(rejected)<=1 and (not rejected or rejected[0] is events[-1]),'Only final solve can reject')
    check.require(len(comm)==len(events)==steps+bool(rejected),'Current packet every solve/physical boundary')
    check.close(a['car'],truth[:steps+1],'Frozen actual car route')
    check.close(a['apply_steps'],np.arange(steps),'Apply immediately at100ms cadence');check.close(a['solve_steps'],np.arange(steps),'Same solve cadence')
    check.close(a['plan_origin_steps'],np.arange(steps),'Absolute plan origin')
    car_error=[]
    for k,e in enumerate(events):
        times=(k+np.arange(n+1))*dt
        if mode=='current_cv':
            expected=np.tile(truth[k],(n+1,1));expected[:,:3]+=np.arange(n+1)[:,None]*dt*truth[k,3:6]
        else:
            expected,_=causal_forecast(truth[k],truth[k-1] if k else None,n,dt)
        if mode in ('current_cv','causal_ctrv'):
            w=0. if k==0 else float(np.angle(np.exp(1j*(truth[k,6]-truth[k-1,6])))/dt)
            d=comm[k]
            check.require(d['mode']==('state_cv' if mode=='current_cv' else 'shared_ctrv'),'Effective channel mode')
            check.require(d['delay_steps']==0 and d['publish_every_steps']==1 and d['drop_probability']==0 and d['received_count']==k+1 and d['pending_count']==0 and d['delivered_this_step']==1,'Every estimator observation immediately received')
            check.close(d['source_estimated_yaw_rate_rad_s'],w,'Only received heading history estimates turn rate',atol=1e-11)
            check.close(d['source_timestamp_s'],k*dt,'Current source timestamp');check.close(d['received_at_s'],k*dt,'Current arrival timestamp')
        check.require(e['step']==e['ready_step']==e['plan_origin_step']==k,'Zero-latency event time')
        check.close(e['frozen_car_forecast'],expected,'Independent coherent vehicle forecast',atol=1e-10)
        check.close(e['car_plan_times_s'],times,'Absolute reference timestamps');check.close(e['frozen_car_forecast_times_s'],times,'Forecast timestamps')
        check.require(e['communication']==comm[k],'Submitted packet provenance');check.close(comm[k]['age_s'],0,'No information age change')
        actual=np.r_[a['drone'][k],a['euler_rpy_rad'][k,:2],a['angular_velocity_body_rad_s'][k],a['yaw_reference_rad'][k]]
        check.close(e['optimization_initial_state13'],actual,'No future drone feedback')
        check.close(e['waiting_prediction_state13'],actual[None,:],'Zero-delay state')
        held=np.zeros(4) if k==0 else a['inputs'][k-1]
        check.close(e['held_input'],held,'Applied old input');check.close(e['slew_reference_input'],held,'Actual input in slew cost')
        check.require(e['warm_pre_shift_stages']==0 and e['warm_total_shift_stages']==(None if k==0 else 1),'Unchanged one-stage warm shift')
        if not e['solver']['accepted']:
            check.require(e['action'] is None and e['applied_step'] is None,'Rejected input not executed');continue
        check.require(e['applied_step']==k,'No delayed or early input');check.close(a['inputs'][k],e['action'],'Executed accepted action')
        check.close(a['drone_predictions'][k,:,0],actual,'Exact initial state parameter',atol=cfg['constraint_tolerance'])
        check.close(a['control_predictions'][k,:,0],e['action'],'Executed first plan input');check.close(a['car_predictions'][k],expected,'Saved complete forecast',atol=1e-10)
        check.close(a['future_car_truth'][k],truth[k:k+n+1],'Separate evaluation truth')
        d=e['solver'];X=a['drone_predictions'][k].T
        _,used_rate=causal_forecast(truth[k],truth[k-1] if k else None,n,dt)
        center=expected[:,:3]+[0.,0.,cfg['framing_mpc']['target_height_m']]
        residual=X[:,3:6]-expected[:,3:6]-used_rate*np.cross([0.,0.,1.],X[:,:3]-center)
        check.require(d['relative_velocity_regularizer'],'Active shared regularizer')
        check.close(d['relative_velocity_times_s'],times,'Velocity stages including terminal')
        check.close(d['relative_forecast_velocity_mps'],expected[:,3:6],'Same-packet forecast velocity')
        check.close(d['relative_forecast_yaw_rate_rad_s'],np.full(n+1,used_rate),'Same-packet rate at every stage',atol=1e-11)
        check.close(d['prediction_relative_velocity_residual_mps'],residual,'Independent relative-rate residual',atol=1e-10)
        car_error.append(np.linalg.norm(expected[:,:3]-truth[k:k+n+1,:3],axis=1))
    relative=a['framing_relative_position']
    check.close(a['selected_bearing_rad'],np.arctan2(relative[:,1],-relative[:,0]),'Descriptive selected bearing, no fixed-shot ranking')
    def stats(x):
        x=np.array(x);return dict(all_horizon_rms=float(np.sqrt(np.mean(x**2))),endpoint_rms=float(np.sqrt(np.mean(x[:,-1]**2))),endpoint_after_bootstrap_rms=float(np.sqrt(np.mean(x[1:,-1]**2))) if len(x)>1 else None,maximum=float(x.max()))
    return dict(car_position_forecast_error_m=stats(car_error),scope='Errors use separate future truth for evaluation only. The causal check uses current and previous immediately received observations;neither mode accesses true future. Bootstrap0 turnrate is retained. CV logs a source rate but ignores it in its prediction.')



def audit_costs_and_stage_slacks(a,events,cfg,mode,check):
    costs=[];maxdiff=0.;dt=cfg['dt'];s=cfg['tracking_mpc'];bounds=cfg['framing_mpc']['following_region'];tol=cfg['constraint_tolerance']
    mount=framing.optical_from_body(s['cam_tilt_deg']);fov=np.tan(np.deg2rad([s['fov_h_deg'],s['fov_v_deg']])/2)
    corners=np.array([[x,y,z] for x in (-2.,2.) for y in (-.9,.9) for z in (0.,1.5)])
    for k,e in enumerate(e for e in events if e['solver']['accepted']):
        d=e['solver'];X=a['drone_predictions'][k];U=a['control_predictions'][k];car=a['car_predictions'][k]
        common=np.asarray(d['prediction_common_slack']);outer=np.asarray(d['prediction_outer_slack_faces_m']);preferred=None if mode=='fixed' else np.asarray(d['prediction_region_slack_faces_m'])
        check.require(common.shape==(3,cfg['horizon']) and np.all(np.isfinite(common)) and np.all(common>=-tol),'Full accepted common slacks')
        if mode=='fixed':check.require(d['prediction_region_slack_faces_m'] is None,'No preferred slack in fixed')
        else:check.require(preferred.shape==(6,cfg['horizon']) and np.all(np.isfinite(preferred)) and np.all(preferred>=-tol),'Full accepted preferred slacks')
        cost=components(X,U,car,np.asarray(d['relative_forecast_yaw_rate_rad_s']),common,preferred,outer,np.asarray(e['slew_reference_input']),cfg,mode)
        total=sum(cost.values());check.close(total,d['objective_value'],'Independent complete objective incl terminal/slacks',atol=1e-7);maxdiff=max(maxdiff,abs(total-d['objective_value']));costs.append(dict(step=e['step'],time_s=e['step']*dt,total=total,**cost))
        for j in range(1,cfg['horizon']+1):
            rotation=framing.rotation_yaw(car[j,6]);delta=X[:3,j]-car[j,:3]-[0,0,cfg['framing_mpc']['target_height_m']];relative=rotation.T@delta
            if preferred is not None:
                violation=np.r_[relative-np.asarray(bounds['preferred_max']),np.asarray(bounds['preferred_min'])-relative]
                check.require(np.all(violation<=preferred[:,j-1]+tol),'Each preferred face covered by its own stage slack')
            optical=(mount@framing.rotation_rpy(X[7,j],X[8,j],X[6,j]).T@(corners@rotation.T+car[j,:3]-X[:3,j]).T).T
            sd,sf,sz=common[:,j-1]
            check.require(np.sum((X[:3,j]-car[j,:3])**2)/s['d_min']**2>=1-sd-tol,'Stage separation slack')
            check.require(np.all(optical[:,2]/s['d_min']>=.8-sz-tol),'Each corner stage depth slack')
            check.require(np.all(np.abs(optical[:,:2])/(s['d_ref']*fov)<=s['fov_margin']*optical[:,2,None]/s['d_ref']+sf+tol),'Each corner stage FOV slack')
    return dict(max_objective_discrepancy=maxdiff,plans=costs,scope='NumPy reconstruction under each submitted forecast; terminal multipliers and optimized slacks included. Different mode objectives are not a common performance score.')


def audit_case(directory,cfg,mode):
    with np.load(directory/'trajectory.npz') as f:a=dict(f)
    events=json.loads((directory/'decisions.json').read_text());comm=json.loads((directory/'communication.json').read_text());manifest=json.loads((directory/'summary.json').read_text());m=manifest['results'][0];check=framing.base.Check();name='framing_'+mode
    check.require(manifest['config']==cfg,'Frozen original configuration');framing.base.source_audit(manifest,check)
    prediction=audit_forecast_and_relative(a,events,comm,cfg,check)
    check.require(m['information_mode']=='causal_ctrv' and m['controller']==name,'Honest controller/information label')
    check.require(m['completed']==(len(a['inputs'])==round(cfg['duration_s']/cfg['dt'])),'Faithful completion')
    for key,value in framing.base.recompute_metrics(a,cfg).items():
        if value is None:check.require(m[key] is None,key)
        else:check.close(m[key],value,key)
    geometry=framing.compare_framing(name,m,a,cfg,check);accepted=[e for e in events if e['solver']['accepted']]
    constraints=framing.check_predicted_constraints(name+'--mujoco_rigid_body--causal_ctrv',a,accepted,cfg,check)
    recurrence=framing.check_same_model_dynamics('common-relative-rate',a,cfg,check)
    X=a['drone_predictions'][:,:,1:];U=a['control_predictions'];tol=cfg['constraint_tolerance']
    check.require(np.all(X[:,2]>=2-tol) and np.all(np.sum(X[:,3:6]**2,axis=1)<=225+tol) and np.all(np.abs(X[:,7:9])<=np.deg2rad(35)+tol),'All predicted physical state bounds')
    force=U[:,:3]+np.array([0,0,9.81])[None,:,None]
    check.require(np.all(np.abs(U[:,:3])<=6+tol) and np.all(np.abs(U[:,3])<=2+tol) and np.all(np.sum(force**2,axis=1)<=625+tol) and np.all(np.sum(force[:,:2]**2,axis=1)<=(force[:,2]*np.tan(np.deg2rad(35)))**2+tol),'All predicted physical input bounds')
    for e in accepted:check.require(e['solver']['max_constraint_residual']<=tol and e['solver']['return_status'] in ('Solve_Succeeded','Solved_To_Acceptable_Level'),'Complete residual gate')
    check.require(windows(a,cfg)==m['set_objective_windows'],'Saved windows recompute exactly')
    costs=audit_costs_and_stage_slacks(a,events,cfg,mode,check)
    reintegration=framing.base.reintegrate(m,a,cfg,check);fine=[];margins=replay_margins(a,cfg,check,directory/'physics-audit.npz',fine)
    result=dict(metrics=m,passed_data_integrity=not check.errors,checks=check.count,errors=check.errors,geometry=geometry,predicted_constraints=constraints,same_model_recurrence=recurrence,
        forecast_audit=prediction,objective_audit=costs,reintegration=reintegration,actual_margins=margins,rejected_decisions=[e for e in events if not e['solver']['accepted']])
    (directory/'case-audit.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');return result


def main():
    p=argparse.ArgumentParser();p.add_argument('archive',type=Path);a=p.parse_args();root=a.archive;protocol=json.loads((root/'protocol.json').read_text());verify(protocol);rows=[]
    for spec in protocol['rows']:
        directory=root/spec['path'];manifest=json.loads((directory/'summary.json').read_text());assert manifest['study_source_sha256']==protocol['source_sha256'] and manifest['protocol_sha256']==hashlib.sha256((root/'protocol.json').read_bytes()).hexdigest()
        assert manifest['effective_forecast_settings']==protocol['effective_forecast_settings']
        r=audit_case(directory,spec['config'],spec['mode']);r['spec']=spec;rows.append(r);print(spec['path'],len(r['errors']),'errors',flush=True)
    errors=[e for r in rows for e in r['errors']];report=dict(planned=6,recorded=len(rows),completed=sum(r['metrics']['completed'] for r in rows),passed_data_integrity=not errors,checks=sum(r['checks'] for r in rows),errors=errors,physical_intervals=sum(r['metrics']['executed_steps'] for r in rows),rows=rows)
    (root/'audit.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');verify(protocol);print(json.dumps({k:v for k,v in report.items() if k!='rows'}))
    if errors:raise SystemExit(1)


if __name__=='__main__':main()
