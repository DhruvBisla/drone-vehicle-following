"""Six frozen objective comparisons with one common relative-motion regularizer."""
import argparse, hashlib, json, shutil
from datetime import datetime, timezone
from pathlib import Path
import numpy as np
import run_tracking_experiment as base
from forecast_execution import simulate
from run_pattern_study import case_config
from run_turning_diagnosis import causal_channel
from drone_following.following_patterns import ShotSchedule
from drone_following.relative_velocity_mpc import RelativeVelocityMPCController
from drone_following.framing import reference_areas
ROOT=Path(__file__).resolve().parents[1]
ROUTES=['smooth_lane_change','speed_weave']
MODES=['fixed','region','region_area']


def controller_for(cfg,mode,enabled=True):
    if mode not in MODES:raise ValueError('Unknown objective')
    settings=dict(cfg['tracking_mpc'],**cfg['framing_mpc'])
    settings.update(visibility_target='box',following_objective='fixed' if mode=='fixed' else 'region')
    settings['weights']=dict(settings['weights'],image_area=1. if mode=='region_area' else 0.)
    return RelativeVelocityMPCController(cfg['horizon'],cfg['dt'],cfg['constraint_tolerance'],relative_velocity_regularizer=enabled,**settings)


def windows(a,cfg,end=None):
    dt=cfg['dt'];t=np.arange(len(a['drone']))*dt;end=t[-1] if end is None else end
    r=a['framing_relative_position'];b=cfg['framing_mpc']['following_region']
    distance=np.linalg.norm(r-np.clip(r,b['preferred_min'],b['preferred_max']),axis=1)
    outer=np.linalg.norm(r-np.clip(r,b['outer_min'],b['outer_max']),axis=1)
    fov=np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'],cfg['mpc']['fov_v_deg']])/2)
    outside=~np.all((a['car_corner_depth']>1e-6)&np.all(np.abs(a['car_corner_uv'])<=fov,axis=2),axis=1)
    center=np.linalg.norm(a['framing_center_uv']/fov,axis=1);area=a['framing_ellipsoid_area']
    target=reference_areas(cfg['mpc']['d_ref'],cfg['mpc']['cam_tilt_deg'])['physical']
    u=a['inputs'];ut=np.arange(len(u))*dt;du=np.diff(np.vstack([np.zeros(4),u]),axis=0)
    rms=lambda x:float(np.sqrt(np.mean(np.asarray(x)**2))) if np.size(x) else None
    output={}
    for name,start,stop in [('full',0.,end),('startup',0.,min(4.,end)),('continuation',4.,end)]:
        mask=(t>=start)&(t<=stop+1e-9)&(t<=end+1e-9)
        if name=='startup':mask &= t<4.
        umask=(ut>=start)&(ut<stop-1e-9)&(ut<end-1e-9)
        if not mask.any():output[name]=None;continue
        valid=mask&np.isfinite(area)
        output[name]=dict(start_s=start,end_s=stop,state_samples=int(mask.sum()),input_samples=int(umask.sum()),
            box_out_pct=float(100*np.mean(outside[mask])),center_image_rms=rms(center[mask]),
            area_relative_error_rms=rms(area[valid]/target-1),area_valid_fraction=float(valid.sum()/mask.sum()),
            preferred_distance_rms_m=rms(distance[mask]),preferred_out_pct=float(100*np.mean(distance[mask]>1e-5)),
            outer_max_excursion_m=float(outer[mask].max()),outer_out_pct=float(100*np.mean(outer[mask]>1e-5)),
            relative_position_mean_m=r[mask].mean(axis=0).tolist(),relative_position_min_m=r[mask].min(axis=0).tolist(),relative_position_max_m=r[mask].max(axis=0).tolist(),
            acceleration_command_change_rate_rms_mps3=rms(np.linalg.norm(du[umask,:3],axis=1)/dt),
            yaw_command_change_rate_rms_rad_s2=rms(du[umask,3]/dt))
    return output


def verify(p):
    for f,h in {**p['source_sha256'],**p['frozen_previous_sha256']}.items():
        assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest()==h,f


def prepare(out):
    prior=ROOT/'results/forecast-delay-20261208';old=json.loads((prior/'protocol.json').read_text())
    cfg=json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text())
    sources=dict(old['source_sha256'])
    for f in ['src/drone_following/relative_velocity_mpc.py','scripts/run_set_objective_study.py']:
        sources[f]=hashlib.sha256((ROOT/f).read_bytes()).hexdigest()
    frozen=dict(old['frozen_previous_sha256'])
    for f in [prior/name for name in ['protocol.json','audit.json','validation.json']]+[prior/r['path']/name for r in old['rows'] for name in ['summary.json','decisions.json','communication.json','trajectory.npz']]:
        frozen[str(f.relative_to(ROOT))]=hashlib.sha256(f.read_bytes()).hexdigest()
    rows=[]
    for route in ROUTES:
        for mode in MODES:
            c=case_config(cfg,route,ShotSchedule());c['controllers']=['framing_'+mode];c['information_modes']=['causal_ctrv']
            rows.append(dict(route=route,mode=mode,path=f'{route}/{mode}',config=c))
    p=dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),conditions=6,rows=rows,source_sha256=sources,frozen_previous_sha256=frozen,
        freeze='Same13state predictor,epsilon.001Nm predictor-only smoothing,true hard-clipped MuJoCo plant,physical parameters,bounds,weights/scales,solver,cold retry,initial state per route,N20,dt.1,18s. No tuning after outcomes. All three use NEW common relative-velocity regularizer; fixed is a new matched comparator, not an old archive.',
        effective_forecast_settings=dict(mode='shared_ctrv',publish_every_steps=1,delay_steps=0,drop_probability=0,message_age_s=0,computation_delay_s=0,control_update_period_s=.1,causal_bootstrap_rate_rad_s=0),
        cfg_override='Original communication fields retained for provenance; injected causal_channel uses effective settings above. Current and previous source observations equal received observations ONLY under this ideal channel.',
        velocity='For every stage including terminal, e_v=v_d-vhat_c-omegahat_c*J*(p_d-p_c_center), weighted ||e_v/3||^2. Forecast velocities and wrapped heading differences come from the same submitted CTRV packet; endpoint one-sided differences. No future truth. Isotropic norm equals car-frame relative-rate norm; zero at any rotational relative equilibrium, no unique position selection. omega0 gives velocity matching.',
        differences=dict(fixed='4*||position-minus-nominal-rear / (2,2,1)||^2; area0',region='4*||six preferred-face slacks / (2,2,1,2,2,1)||^2; area0',region_area='Same preferred-face cost, plus1*(guarded ellipsoid area/common guarded rear reference-1)^2'),
        shared='Velocity1,image-center4;terminal3 multiplies position/region,velocity,center,area. Image-motion.2,acceleration.3,yawrate.2,input-change.6,common soft slack1000L1+L2,outer soft1000L1+L2. No car-heading yaw cost. Preferred slack does not shrink physical feasible projection but can change NLP difficulty.',
        initialization='All three per route share nominal rear(-12,0,12tan25deg) above car center. Velocity equals current car velocity,level yaw=current car heading,bodyomega0,yawref=current yaw,initial held hover. Not turning equilibrium. No pose overwrite.',
        evaluation='Full0..18,startup0<=t<4,continuation4<=t<=18 (not steady). Cross-objective ranking uses only common physical coverage when partial; full observed records separately. Completion,2ms actual bounds,whole-car FOV,center/area,preferred-distance,relative trajectories/viewpoint,command changes,runtime. Fixedpoint RMSE not a set ranking metric. Accepted objective components saved/recomputed; actual area unguarded local-Jacobian, not exact silhouette.',
        plan_adaptation='PDF set-based-camera-aware-drone-nmpc-basic-plan.pdf preferred-set and area principles, not full reproduction. Existing13state rather than7state,25deg/70x45camera,causal noiseless CTRV not noisy CV,soft outer not hard; existing shared weights plus explicit common velocity regularizer. Physical hard bounds unchanged; no safety/recursive feasibility or hardware/real-time guarantee.',
        scope='Six records on two previously used varying-speed/curvature routes. Stop and review after six plus audit; at most two future200ms candidate runs only after explicit evidence review.')
    verify(p);out.mkdir(parents=True,exist_ok=False)
    for f in sources:
        dest=out/'source_snapshot'/f;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/f,dest)
    (out/'protocol.json').write_text(json.dumps(p,indent=2)+'\n')


def execute(out,route,mode):
    p=json.loads((out/'protocol.json').read_text());verify(p)
    row=next(r for r in p['rows'] if r['route']==route and r['mode']==mode);cfg=row['config'];directory=out/row['path'];directory.mkdir(parents=True,exist_ok=False)
    m,events,a,comm=simulate(cfg,'current_state_cv',0,controller_for(cfg,mode),'B',forecast_channel=causal_channel(cfg['horizon'],cfg['dt']))
    a['selected_bearing_rad']=np.arctan2(a['framing_relative_position'][:,1],-a['framing_relative_position'][:,0])
    m.update(controller='framing_'+mode,information_mode='causal_ctrv',set_objective_windows=windows(a,cfg),relative_velocity_regularizer=True,
        timing_scope='Zero prescribed computation latency;100ms control update; offline walltime is separate.',study_scope=p['scope'])
    report=base.manifest(cfg);report.update(results=[m],study_source_sha256=p['source_sha256'],protocol_sha256=hashlib.sha256((out/'protocol.json').read_bytes()).hexdigest(),effective_forecast_settings=p['effective_forecast_settings'])
    np.savez_compressed(directory/'trajectory.npz',**a)
    for name,value in [('summary',report),('decisions',events),('communication',comm)]:
        (directory/f'{name}.json').write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
    verify(p);print(route,mode,m['executed_steps'],flush=True)
    return 0 if m['completed'] else 2


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--prepare',action='store_true');p.add_argument('--route',choices=ROUTES);p.add_argument('--mode',choices=MODES);a=p.parse_args()
    if a.prepare:prepare(a.output)
    elif a.route and a.mode:raise SystemExit(execute(a.output,a.route,a.mode))
    else:p.error('Choose prepare or route/mode')
