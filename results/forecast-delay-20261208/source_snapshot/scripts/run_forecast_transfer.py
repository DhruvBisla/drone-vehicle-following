"""Four frozen rear-shot forecast comparisons on previously used varying routes."""
import argparse, hashlib, json, shutil
from datetime import datetime, timezone
from pathlib import Path
import numpy as np
import run_tracking_experiment as base
from forecast_execution import simulate
from run_pattern_study import case_config, controller_for, evaluate_pattern, reference_geometry
from run_turning_diagnosis import causal_channel
from drone_following.following_patterns import ShotSchedule, pattern_reference
from drone_following.scenarios import car_trajectory
from drone_following.state import CarState

ROOT = Path(__file__).resolve().parents[1]
ROUTES = ['smooth_lane_change', 'speed_weave']
MODES = ['current_cv', 'causal_ctrv']


def analytic_derivatives(route, t):
    """Offline evaluation only; never passed to the channel or controller."""
    t = np.asarray(t); zeros = np.zeros_like(t)
    car = car_trajectory(len(t), float(t[1]-t[0]), route)
    if route == 'smooth_lane_change':
        w = 2*np.pi/12
        accel = np.column_stack([zeros+.08, 3*w*w*np.cos(w*t), zeros])
        jerk = np.column_stack([zeros, -3*w**3*np.sin(w*t), zeros])
    elif route == 'speed_weave':
        accel = np.column_stack([.48*np.cos(.4*t), .98*np.cos(.7*t), zeros])
        jerk = np.column_stack([-.192*np.sin(.4*t), -.686*np.sin(.7*t), zeros])
    else:
        raise ValueError('Only the two frozen routes have analytic diagnostics')
    v = car[:, 3:6]; den = np.sum(v[:, :2]**2, axis=1)
    cross = v[:,0]*accel[:,1]-v[:,1]*accel[:,0]
    omega = cross/den
    alpha = (v[:,0]*jerk[:,1]-v[:,1]*jerk[:,0])/den-cross*2*np.sum(v[:,:2]*accel[:,:2],axis=1)/den**2
    return car, accel, omega, alpha


def make_channel(mode, cfg):
    if mode == 'current_cv':
        return base.information_prediction('current_state_cv', cfg['horizon'], cfg['dt'], cfg['communication'])
    if mode == 'causal_ctrv':
        return causal_channel(cfg['horizon'], cfg['dt'])
    raise ValueError('Unknown forecast mode')


def offline_checks(cfg):
    """Pre-run rate/kinematics and exogenous forecast errors, no closed-loop tuning."""
    n, dt = cfg['horizon'], cfg['dt']; count = round(cfg['duration_s']/dt)
    results = {}
    for route in ROUTES:
        fine_t = np.arange(round((cfg['duration_s']+n*dt)/.002)+1)*.002
        car, accel, omega, alpha = analytic_derivatives(route, fine_t)
        ref = pattern_reference(car, fine_t, ShotSchedule(), **reference_geometry(cfg),
                                yaw_rate=omega, yaw_acceleration=alpha, car_acceleration=accel)
        force = ref['acceleration']+[0,0,9.81]
        checks = dict(yaw_rate_range_rad_s=[float(omega.min()),float(omega.max())],
                      max_abs_yaw_acceleration_rad_s2=float(abs(alpha).max()),
                      max_reference_speed_mps=float(np.linalg.norm(ref['velocity'],axis=1).max()),
                      max_reference_acceleration_components_mps2=abs(ref['acceleration']).max(axis=0).tolist(),
                      max_reference_force_N=float(np.linalg.norm(force,axis=1).max()),
                      max_reference_tilt_deg=float(np.rad2deg(np.arctan2(np.linalg.norm(force[:,:2],axis=1),force[:,2])).max()))
        assert checks['max_reference_speed_mps']<15 and max(checks['max_reference_acceleration_components_mps2'])<6 and checks['max_reference_tilt_deg']<35 and checks['max_reference_force_N']<25
        truth = car_trajectory(count+n+1, dt, route); times=np.arange(count)*dt
        trueomega=analytic_derivatives(route,np.arange(count+n+1)*dt)[2][:count]
        forecasts={}
        for mode in MODES:
            channel=make_channel(mode,cfg);car_errors=[];shot_errors=[];rate_est=[]
            for k in range(count):
                row=truth[k];states,log=channel.predict(k,CarState(k*dt,row[:3],row[3:6],row[6]))
                predicted=np.array([base.state_vector(s) for s in states]);future=truth[k:k+n+1];tt=(k+np.arange(n+1))*dt
                rp=pattern_reference(predicted,tt,ShotSchedule(),**reference_geometry(cfg))['position']
                rt=pattern_reference(future,tt,ShotSchedule(),**reference_geometry(cfg))['position']
                car_errors.append(np.linalg.norm(predicted[:,:3]-future[:,:3],axis=1));shot_errors.append(np.linalg.norm(rp-rt,axis=1))
                # CV may log a source estimate but does not USE it in its forecast.
                rate_est.append(0. if mode=='current_cv' else log['source_estimated_yaw_rate_rad_s'])
            car_errors=np.array(car_errors);shot_errors=np.array(shot_errors)
            windows={}
            for name,mask in [('full',times>=0),('startup',times<4),('continuation',times>=4)]:
                windows[name]=dict(car_endpoint_rmse_m=float(np.sqrt(np.mean(car_errors[mask,-1]**2))),
                                   shot_endpoint_rmse_m=float(np.sqrt(np.mean(shot_errors[mask,-1]**2))),
                                   used_rate_rmse_rad_s=float(np.sqrt(np.mean((np.array(rate_est)[mask]-trueomega[mask])**2))))
            forecasts[mode]=dict(windows=windows,time_s=times.tolist(),car_endpoint_error_m=car_errors[:,-1].tolist(),shot_endpoint_error_m=shot_errors[:,-1].tolist(),used_rate_rad_s=rate_est)
        results[route]=dict(kinematics=checks,true_yaw_rate_rad_s=trueomega.tolist(),forecast=forecasts)
    return dict(routes=results,scope='Exogenous offline evaluation before closed-loop runs. Analytic derivatives/true future are evaluation-only. Both speed and curvature vary; this is not pure-curvature isolation. Kinematic checks do not prove closed-loop feasibility. Windows0<=t<4,4<=t<18; state metrics also include the final18s sample.')


def verify(p):
    for f,h in {**p['source_sha256'],**p['frozen_previous_sha256']}.items():
        assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest()==h,f


def prepare(out):
    prior=ROOT/'results/turning-diagnosis-20261208';old=json.loads((prior/'protocol.json').read_text())
    cfg=json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text());checks=offline_checks(cfg)
    sources=dict(old['source_sha256']);sources['scripts/run_forecast_transfer.py']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    frozen=dict(old['baseline_data_sha256'])
    for f in [prior/name for name in ['protocol.json','audit.json','validation.json']]+[prior/r['path']/name for r in old['rows'] for name in ['summary.json','decisions.json','communication.json','trajectory.npz']]:
        frozen[str(f.relative_to(ROOT))]=hashlib.sha256(f.read_bytes()).hexdigest()
    shot=ShotSchedule()
    rows=[dict(route=route,mode=mode,shot='rear',schedule=shot.to_dict(),path=f'{route}/{mode}',config=case_config(cfg,route,shot)) for route in ROUTES for mode in MODES]
    p=dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),conditions=4,rows=rows,source_sha256=sources,frozen_previous_sha256=frozen,
           freeze='Only coherent forecast model varies within each route. Same initial state,13state drone predictor,MuJoCo plant,camera,cost weights/bounds,solver,N20,dt0.1,18s. No oracle,side shots,transitions,new route,tuning or extra mechanism.',
           effective_forecast_settings=dict(publish_every_steps=1,delay_steps=0,drop_probability=0,message_age_s=0,computation_delay_s=0,causal_bootstrap_rate_rad_s=0),
           cfg_override='Original config communication and information_modes fields retained for baseline provenance; make_channel injects current-CV or causal-CTRV with effective settings above.',
           evaluation='Full0–18s,startup0<=t<4,continuation4<=t<=18; continuation is not called steady state. Compare each pair only over shared physical coverage, with each full observed record separately. Preserve failures and all metric tradeoffs; no tuning based on outcome.',
           scope='Two previously used routes with both speed and curvature variation, newly compared for fixed rear-shot CV vs CTRV. Not held-out routes or a pure-curvature causal isolation. Finite noiseless/zero-delay offline transfer check.')
    verify(p);out.mkdir(parents=True,exist_ok=False)
    for f in sources:
        dest=out/'source_snapshot'/f;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/f,dest)
    (out/'protocol.json').write_text(json.dumps(p,indent=2)+'\n')
    (out/'offline-checks.json').write_text(json.dumps(checks,indent=2,allow_nan=False)+'\n')


def execute(out,route,mode):
    p=json.loads((out/'protocol.json').read_text());verify(p)
    row=next(r for r in p['rows'] if r['route']==route and r['mode']==mode);cfg=row['config'];shot=ShotSchedule(**row['schedule'])
    directory=out/row['path'];directory.mkdir(parents=True,exist_ok=False)
    m,events,a,comm=simulate(cfg,'current_state_cv',0,controller_for(cfg,shot),'B',forecast_channel=make_channel(mode,cfg))
    m.update(controller='framing_fixed',information_mode=mode,pattern='rear',pattern_metrics=evaluate_pattern(a,cfg,shot),forecast_scope=p['scope'])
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
