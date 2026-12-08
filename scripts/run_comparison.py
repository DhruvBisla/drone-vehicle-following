"""Reproduce the team MPC with explicit information modes and checked solves."""
import argparse
from datetime import datetime, timezone
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import subprocess
import time

import numpy as np
from drone_following.controller import MPCController, SolveFailure
from drone_following.dynamics import step
from drone_following.state import CarState, DroneState
from drone_following.team_mpc import generate_car_trajectory
from drone_following.v2v import transmit_current_state, predict_constant_velocity

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR', str(ROOT/'.cache/matplotlib'))
os.environ.setdefault('XDG_CACHE_HOME', str(ROOT/'.cache'))
os.environ['MPLBACKEND'] = 'Agg'


def image_coordinates(drone, car, tilt):
    dp = car[:3] - drone[:3]
    c,s = np.cos(drone[6]),np.sin(drone[6])
    xb,yb,zb = c*dp[0]+s*dp[1],-s*dp[0]+c*dp[1],dp[2]
    ct,st = np.cos(tilt),np.sin(tilt)
    optical = np.array([-yb,-(st*xb+ct*zb),ct*xb-st*zb])
    uv = optical[:2]/optical[2] if optical[2]>1e-6 else np.array([np.nan,np.nan])
    return uv,optical[2]


def run(mode,cfg,car):
    dt,n = cfg['dt'],cfg['horizon']
    num = round(cfg['duration_s']/dt)
    x = np.array(cfg['initial_state'])
    state = DroneState(x[:3],x[3:6],x[6])
    controller = MPCController(n,dt,cfg['constraint_tolerance'],**cfg['mpc'])
    history,actions,logs,carpred,dronepred = [x.copy()],[],[],[],[]
    for k in range(num):
        now = CarState(k*dt,car[k,:3],car[k,3:6],car[k,6])
        if mode == 'current_state_cv':
            prediction = predict_constant_velocity(transmit_current_state(now),n,dt)
        elif mode == 'perfect_lookahead':
            prediction = tuple(CarState((k+j)*dt,row[:3],row[3:6],row[6]) for j,row in enumerate(car[k:k+n+1]))
        else:
            raise ValueError(mode)
        try:
            solution = controller.solve(state,prediction)
        except SolveFailure as failure:
            logs.append({'step':k,'time_s':k*dt,**failure.diagnostics})
            break
        logs.append({'step':k,'time_s':k*dt,**solution.diagnostics})
        action = solution.action
        state = step(state,action[:3],action[3],dt)
        history.append(np.r_[state.position,state.velocity,state.yaw])
        actions.append(action)
        carpred.append(np.array([np.r_[s.position,s.velocity,s.yaw] for s in prediction]))
        dronepred.append(solution.states)
    states = np.array(history)
    inputs = np.array(actions).reshape(-1,4)
    actual_car = car[:len(states)]
    projections = [image_coordinates(x,c,np.deg2rad(cfg['mpc']['cam_tilt_deg'])) for x,c in zip(states,actual_car)]
    uv,depth = np.array([a for a,b in projections]),np.array([b for a,b in projections])
    valid = depth>1e-6
    limit = np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'],cfg['mpc']['fov_v_deg']])/2)
    visible = valid & np.all(np.abs(uv)<=limit,axis=1)
    tight = valid & np.all(np.abs(uv)<=limit*cfg['mpc']['fov_margin'],axis=1)
    dist = np.linalg.norm(states[:,:3]-actual_car[:,:3],axis=1)
    solve_ms = np.array([x['solve_ms'] for x in logs])
    yaw_error = np.arctan2(np.sin(states[:,6]-actual_car[:,6]),np.cos(states[:,6]-actual_car[:,6]))
    metrics = {
        'mode':mode,'completed':len(actions)==num,'requested_steps':num,'executed_steps':len(actions),
        'evaluated_duration_s':len(actions)*dt,'accepted_solves':sum(x['accepted'] for x in logs),
        'failed_solves':sum(not x['accepted'] for x in logs),
        'standoff_rmse_m':float(np.sqrt(np.mean((dist-cfg['mpc']['d_ref'])**2))),
        'minimum_distance_m':float(dist.min()),
        'max_unsoftened_distance_violation_m':float(np.maximum(cfg['mpc']['d_min']-dist,0).max()),
        'distance_violation_fraction':float(np.mean(dist<cfg['mpc']['d_min']-1e-5)),
        'minimum_altitude_m':float(states[:,2].min()),
        'max_altitude_violation_m':float(np.maximum(2.-states[:,2],0).max()),
        'invalid_depth_fraction':float(np.mean(~valid)),
        'out_of_physical_fov_fraction':float(np.mean(~visible)),
        'out_of_tightened_fov_fraction':float(np.mean(~tight)),
        'image_center_rms_normalized_valid_depth_only':float(np.sqrt(np.mean(np.sum(uv[valid]**2,axis=1)))) if valid.any() else None,
        'heading_error_rms_rad':float(np.sqrt(np.mean(yaw_error**2))),
        'solve_ms_median':float(np.median(solve_ms)), 'solve_ms_p95':float(np.percentile(solve_ms,95)),
        'solve_ms_max':float(solve_ms.max()),'deadline_exceedance_fraction':float(np.mean(solve_ms>1000*dt)),
        'max_acceleration_component_mps2':float(np.abs(inputs[:,:3]).max()) if len(inputs) else None,
        'jerk_rms_mps3':float(np.sqrt(np.mean(np.sum((np.diff(inputs[:,:3],axis=0)/dt)**2,axis=1)))) if len(inputs)>1 else None,
        'metric_scope':'All realized state samples including initial state; fractions are sample fractions. Partial runs must not be compared as full successes.'}
    arrays = {'drone':states,'car':actual_car,'inputs':inputs,'image_uv':uv,'optical_depth':depth,
              'car_predictions':np.array(carpred),'drone_predictions':np.array(dronepred)}
    return metrics,logs,arrays


def figures(results,cfg,out):
    import matplotlib.pyplot as plt
    fig,axs = plt.subplots(2,2,figsize=(10,7),layout='constrained')
    colors = ['#286c94','#b65e39']
    car = max((a['car'] for m,l,a in results),key=len)
    axs[0,0].plot(car[:,0],car[:,1],color='black',label='Car')
    for (metrics,logs,a),color in zip(results,colors):
        label = metrics['mode'] + ('' if metrics['completed'] else ' (stopped)')
        t = np.arange(len(a['drone']))*cfg['dt']
        axs[0,0].plot(a['drone'][:,0],a['drone'][:,1],color=color,label=label)
        dist = np.linalg.norm(a['drone'][:,:3]-a['car'][:,:3],axis=1)
        axs[0,1].plot(t,dist,color=color,label=label)
        axs[1,0].plot(t,np.linalg.norm(a['image_uv'],axis=1),color=color,label=label)
        axs[1,1].plot([x['time_s'] for x in logs],[x['solve_ms'] for x in logs],color=color,label=label)
    axs[0,0].set(xlabel='World x [m]',ylabel='World y [m]',title='Realized trajectories');axs[0,0].axis('equal')
    axs[0,1].axhline(cfg['mpc']['d_ref'],color='gray',ls='--',label='Desired standoff')
    axs[0,1].axhline(cfg['mpc']['d_min'],color='red',ls=':',label='Soft safety buffer')
    axs[0,1].set(xlabel='Time [s]',ylabel='Distance [m]',title='Realized 3D standoff')
    axs[1,0].set(xlabel='Time [s]',ylabel='Normalized image-center error',title='Positive-depth samples only')
    axs[1,1].axhline(1000*cfg['dt'],color='gray',ls='--',label='Sampling period')
    axs[1,1].set(xlabel='Time [s]',ylabel='Solve + validation time [ms]',title='Computation (single run)')
    for ax in axs.flat: ax.grid(alpha=.2);ax.legend(fontsize=7)
    fig.suptitle('Team MPC baseline: exact-state CV vs perfect future lookahead')
    fig.savefig(out/'comparison.png',dpi=180);fig.savefig(out/'comparison.pdf');plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,default=ROOT/'configs/team_mpc.json')
    parser.add_argument('--output',type=Path,default=ROOT/'outputs'/datetime.now(timezone.utc).strftime('comparison-%Y%m%dT%H%M%S%fZ'))
    args = parser.parse_args()
    if args.output.exists() and any(args.output.iterdir()):
        parser.error('Output directory must be new or empty to preserve previous runs')
    cfg = json.loads(args.config.read_text())
    num=round(cfg['duration_s']/cfg['dt'])
    if num<1 or not np.isclose(num*cfg['dt'],cfg['duration_s']): parser.error('Duration must be a positive multiple of dt')
    p,v,y=generate_car_trajectory(num+cfg['horizon']+1,cfg['dt'])
    car=np.column_stack([p.T,v.T,y.T])
    out=args.output;out.mkdir(parents=True,exist_ok=True)
    results=[]
    for mode in ['current_state_cv','perfect_lookahead']:
        metrics,logs,arrays=run(mode,cfg,car);results.append((metrics,logs,arrays))
        np.savez_compressed(out/f'{mode}.npz',**arrays)
        (out/f'{mode}-diagnostics.json').write_text(json.dumps(logs,indent=2,allow_nan=False)+'\n')
        print(json.dumps(metrics,indent=2,allow_nan=False),flush=True)
    try:
        revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
        dirty=bool(subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True).strip())
    except subprocess.CalledProcessError: revision='unavailable';dirty=True
    source_paths=['src/drone_following/team_mpc.py','src/drone_following/controller.py','src/drone_following/dynamics.py','src/drone_following/state.py','src/drone_following/v2v.py','scripts/run_comparison.py','uv.lock']
    report={'kind':'preliminary_closed_loop_simulation_not_physical_validation','timestamp_utc':datetime.now(timezone.utc).isoformat(),'config':cfg,'git_commit':revision,'working_tree_dirty':dirty,'source_sha256':{p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in source_paths},'packages':{p:importlib.metadata.version(p) for p in ['numpy','casadi','matplotlib']},'results':[x[0] for x in results]}
    (out/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    figures(results,cfg,out)
    print(f'Saved reproducible simulation artifacts to {out}')
    return 0 if all(x[0]['completed'] for x in results) else 2


if __name__=='__main__':
    raise SystemExit(main())
