"""Independent shot-reference reconstruction, causal timing and2ms replay."""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
import audit_framing_results as framing
from audit_application_alignment import check_timing
from audit_actual_margins import replay_margins
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'))
from run_pattern_study import verify


def requested(schedule,t):
    t=np.asarray(t);b0=np.deg2rad(schedule['from_deg']);b1=np.deg2rad(schedule['beta_deg']);kind=schedule['kind']
    if kind=='steady':return np.full_like(t,b1),np.zeros_like(t)
    if kind=='step':return np.where(t>=schedule['start_s']-1e-12,b1,b0),np.zeros_like(t)
    s=np.clip((t-schedule['start_s'])/schedule['duration_s'],0,1)
    return b0+(b1-b0)*s**3*(10+s*(-15+6*s)),(b1-b0)*30*s**2*(1-s)**2/schedule['duration_s']


def check_reference(arrays,events,m,cfg,schedule,check):
    geometry=cfg['tracking_mpc'];rho=geometry['d_ref']*np.cos(np.deg2rad(geometry['cam_tilt_deg']));h=geometry['d_ref']*np.sin(np.deg2rad(geometry['cam_tilt_deg']))
    for i,e in enumerate(events):
        check.require(e['solver'].get('accepted',False) or e is events[-1],'Retain only final rejection')
        if not e['solver']['accepted']:continue
        f=np.array(e['frozen_car_forecast']);t=np.array(e['car_plan_times_s']);beta,rate=requested(schedule,t);angle=f[:,6]-beta
        p=f[:,:3]+np.column_stack([-rho*np.cos(angle),-rho*np.sin(angle),np.full(len(t),h+cfg['framing_mpc']['target_height_m'])])
        # The fixed current-CV vehicle forecast has no heading rotation.
        v=f[:,3:6]+np.column_stack([-rho*rate*np.sin(angle),rho*rate*np.cos(angle),np.zeros(len(t))])
        saved=e['solver']['pattern_reference'];check.close(saved['position'],p,f'Reference position{i}',atol=1e-11)
        check.close(saved['velocity'],v,f'Causal complete reference velocity{i}',atol=1e-11)
        check.close(saved['beta'],beta,f'Known requested beta{i}',atol=1e-12)
        check.close(saved['beta_dot'],rate,f'Finite pattern feedforward{i}',atol=1e-12)
        check.close(saved['car_yaw_rate'],np.zeros(len(t)),f'No future true turn rate{i}')
        check.close(e['solver']['pattern_reference_times_s'],t,f'Absolute schedule timestamps{i}')
        check.require(e['solver']['shot_schedule']==schedule,f'Frozen schedule{i}')
        check.require(e['solver']['prediction_region_slack_max_m'] is None,'No preferred-region tether')
    t=np.arange(len(arrays['drone']))*cfg['dt'];beta,_=requested(schedule,t);relative=arrays['framing_relative_position']
    actual=np.arctan2(relative[:,1],-relative[:,0]);error=np.angle(np.exp(1j*(actual-beta)))
    desired=np.column_stack([-rho*np.cos(beta),rho*np.sin(beta),np.full(len(t),h)])
    position_error=np.linalg.norm(relative-desired,axis=1)
    for name,value in [('pattern_beta_requested_rad',beta),('pattern_beta_actual_rad',actual),('pattern_bearing_error_rad',error),('pattern_position_error_m',position_error)]:check.close(arrays[name],value,'Independent '+name,atol=1e-11)
    windows=[('full',t>=0),('before_preview',t<4),('preview_before_switch',(t>=4)&(t<6)),('transition',(t>=6)&(t<12)),('post',t>=12)]
    for name,mask in windows:
        record=m['pattern_metrics']['windows'][name];check.require(record['samples']==int(mask.sum()),'Window exposure '+name)
        if mask.any():
            check.close(record['bearing_rmse_deg'],np.sqrt(np.mean(np.rad2deg(error[mask])**2)),'Bearing RMS '+name)
            check.close(record['position_rmse_m'],np.sqrt(np.mean(position_error[mask]**2)),'Position RMS '+name)
            limit=np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'],cfg['mpc']['fov_v_deg']])/2)
            outside=~np.all((arrays['car_corner_depth']>1e-6)&np.all(np.abs(arrays['car_corner_uv'])<=limit,axis=2),axis=1)
            check.close(record['box_out_pct'],np.mean(outside[mask])*100,'Window FOV '+name)
            area=arrays['framing_ellipsoid_area'];valid=mask&np.isfinite(area)
            if valid.any():check.close(record['area_relative_error_rms'],np.sqrt(np.mean((area[valid]/m['framing_reference_area']['physical']-1)**2)),'Window common area '+name)
    check.close(m['pattern_metrics']['common_area_target'],m['framing_reference_area']['physical'],'Same rear-view area reference')
    du=np.diff(np.vstack([np.zeros(4),arrays['inputs']]),axis=0)
    if len(du):
        check.close(m['pattern_metrics']['input_delta_rms'],np.sqrt(np.mean(du**2,axis=0)),'Actual command differences')
        check.close(m['pattern_metrics']['acceleration_command_change_rate_rms_mps3'],np.sqrt(np.mean(np.sum(du[:,:3]**2,axis=1)))/cfg['dt'],'Actual command-change RMS')
    check.close(arrays['euler_rpy_rad'][0,:2],[0,0],'Initial level attitude');check.close(arrays['angular_velocity_body_rad_s'][0],[0,0,0],'Initial body rate')
    check.close(arrays['yaw_reference_rad'][0],arrays['drone'][0,6],'Initial persistent yaw memory')
    return dict(independent_reference_checks=True,initialization='Nominal mode position and level look-at; car translational velocity,zero omega. No true turning equilibrium initialization.')


def audit_case(directory,cfg,schedule):
    with np.load(directory/'trajectory.npz') as f:a=dict(f)
    events=json.loads((directory/'decisions.json').read_text());comm=json.loads((directory/'communication.json').read_text())
    manifest=json.loads((directory/'summary.json').read_text());m=manifest['results'][0];check=framing.base.Check()
    check.require(manifest['config']==cfg,'Frozen case configuration');framing.base.source_audit(manifest,check)
    accepted=check_timing(a,events,comm,cfg,0,'current_state_cv','B',check)
    check.require(m['completed']==(len(a['inputs'])==round(cfg['duration_s']/cfg['dt'])) and m['executed_steps']==len(a['inputs']),'Faithful completion and exposure')
    check.require(m['controller']=='framing_fixed','Explicit fixed objective label')
    for key,value in framing.base.recompute_metrics(a,cfg).items():
        if value is None:check.require(m[key] is None,key)
        else:check.close(m[key],value,key)
    geometry=framing.compare_framing('framing_fixed',m,a,cfg,check)
    constraints=framing.check_predicted_constraints('framing_fixed--mujoco_rigid_body--current_state_cv',a,accepted,cfg,check)
    recurrence=framing.check_same_model_dynamics('patterns',a,cfg,check)
    ref=check_reference(a,events,m,cfg,schedule,check);X=a['drone_predictions'][:,:,1:];U=a['control_predictions'];tol=cfg['constraint_tolerance']
    check.require(np.all(X[:,2]>=2-tol),'Predicted altitude');check.require(np.all(np.sum(X[:,3:6]**2,axis=1)<=225+tol),'Predicted speed')
    check.require(np.all(np.abs(X[:,7:9])<=np.deg2rad(35)+tol),'Predicted tilt')
    check.require(np.all(np.abs(U[:,:3])<=6+tol) and np.all(np.abs(U[:,3])<=2+tol),'Input bounds')
    force=U[:,:3]+np.array([0,0,9.81])[None,:,None]
    check.require(np.all(np.sum(force**2,axis=1)<=625+tol),'Force norm');check.require(np.all(np.sum(force[:,:2]**2,axis=1)<=(force[:,2]*np.tan(np.deg2rad(35)))**2+tol),'Force cone')
    for e in accepted:
        check.require(e['solver']['return_status'] in ('Solve_Succeeded','Solved_To_Acceptable_Level') and e['solver']['max_constraint_residual']<=tol,'Accepted complete NLP gate')
    replay=framing.base.reintegrate(m,a,cfg,check);fine=[];margins=replay_margins(a,cfg,check,directory/'physics-audit.npz',fine)
    return dict(metrics=m,passed_data_integrity=not check.errors,checks=check.count,errors=check.errors,geometry=geometry,predicted_constraints=constraints,same_model_recurrence=recurrence,
                reference_audit=ref,reintegration=replay,actual_margins=margins,rejected_decisions=[e for e in events if not e['solver']['accepted']])


def main():
    p=argparse.ArgumentParser();p.add_argument('archive',type=Path);root=p.parse_args().archive;protocol=json.loads((root/'protocol.json').read_text());verify(protocol);rows=[]
    for spec in protocol['rows']:
        directory=root/spec['path'];manifest=json.loads((directory/'summary.json').read_text())
        assert manifest['study_source_sha256']==protocol['source_sha256'] and manifest['protocol_sha256']==hashlib.sha256((root/'protocol.json').read_bytes()).hexdigest()
        r=audit_case(directory,spec['config'],spec['schedule']);r['spec']=spec;rows.append(r);print(spec['path'],len(r['errors']),'errors',flush=True)
    errors=[e for r in rows for e in r['errors']];report=dict(planned=10,recorded=len(rows),completed=sum(r['metrics']['completed'] for r in rows),checks=sum(r['checks'] for r in rows),passed_data_integrity=not errors,errors=errors,physical_intervals=sum(r['metrics']['executed_steps'] for r in rows),rows=rows)
    verify(protocol);(root/'audit.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print(json.dumps({k:v for k,v in report.items() if k!='rows'}));assert len(rows)==10
    if errors:raise SystemExit(1)


if __name__=='__main__':main()
