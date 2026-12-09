"""Frozen ten-case filming-task study; current CV, zero computation latency."""
import argparse,hashlib,json,shutil
from copy import deepcopy
from datetime import datetime,timezone
from pathlib import Path
import numpy as np
import run_tracking_experiment as base
import run_application_alignment as timing
from drone_following.following_patterns import ShotSchedule,pattern_reference
from drone_following.pattern_mpc import PatternMPCController
from drone_following.scenarios import car_trajectory
from drone_following.state import CarState
ROOT=Path(__file__).resolve().parents[1]
ROUTES=['straight','constant_radius_turn']
SHOTS={'rear':ShotSchedule(),'left':ShotSchedule(beta_deg=30),'right':ShotSchedule(beta_deg=-30),
       'step':ShotSchedule(kind='step',beta_deg=30),'smooth':ShotSchedule(kind='quintic',beta_deg=30)}


def reference_geometry(cfg):
    s=cfg['tracking_mpc'];angle=np.deg2rad(s['cam_tilt_deg'])
    return dict(rho=s['d_ref']*np.cos(angle),height=s['d_ref']*np.sin(angle),center_height=cfg['framing_mpc']['target_height_m'])


def controller_for(cfg,shot):
    settings=dict(cfg['tracking_mpc'],**cfg['framing_mpc']);settings.update(visibility_target='box',following_objective='fixed')
    settings['weights']=dict(settings['weights'],image_area=0.)
    return PatternMPCController(cfg['horizon'],cfg['dt'],cfg['constraint_tolerance'],shot_schedule=shot,**settings)


def case_config(cfg,route,shot):
    cfg=deepcopy(cfg);cfg.update(scenario=route,controllers=['framing_fixed'],information_modes=['current_state_cv'])
    row=car_trajectory(1,cfg['dt'],route)[0];beta=shot.evaluate([0.])[0][0]
    geometry=reference_geometry(cfg);rho,h=geometry['rho'],geometry['height']
    yaw=row[6]-beta;position=row[:3]+[-rho*np.cos(yaw),-rho*np.sin(yaw),h+cfg['framing_mpc']['target_height_m']]
    cfg['initial_state']=np.r_[position,row[3:6],yaw].tolist()
    return cfg


def evaluate_pattern(arrays,cfg,shot):
    t=np.arange(len(arrays['drone']))*cfg['dt'];car=arrays['car'];x=arrays['drone'];relative=arrays['framing_relative_position']
    refs=pattern_reference(car,t,shot,**reference_geometry(cfg));actual_beta=np.arctan2(relative[:,1],-relative[:,0])
    error=np.arctan2(np.sin(actual_beta-refs['beta']),np.cos(actual_beta-refs['beta']))
    position_error=np.linalg.norm(relative-refs['relative'],axis=1)
    arrays.update(pattern_beta_requested_rad=refs['beta'],pattern_beta_actual_rad=actual_beta,
                  pattern_bearing_error_rad=error,pattern_position_error_m=position_error,
                  pattern_reference_position_world=refs['position'],pattern_reference_velocity_truth_diagnostic=refs['velocity'])
    fov=np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'],cfg['mpc']['fov_v_deg']])/2)
    outside=~np.all((arrays['car_corner_depth']>1e-6)&np.all(np.abs(arrays['car_corner_uv'])<=fov,axis=2),axis=1)
    from drone_following.framing import reference_areas
    area=arrays['framing_ellipsoid_area'];target=reference_areas(cfg['mpc']['d_ref'],cfg['mpc']['cam_tilt_deg'])['physical']
    center=np.linalg.norm(arrays['framing_center_uv']/fov,axis=1)
    rms=lambda x:float(np.sqrt(np.mean(np.asarray(x)**2))) if len(x) else None
    windows={}
    for name,mask in [('full',t>=0),('before_preview',t<4),('preview_before_switch',(t>=4)&(t<6)),('transition',(t>=6)&(t<12)),('post',(t>=12))]:
        valid=mask&np.isfinite(area)
        windows[name]=dict(samples=int(mask.sum()),bearing_rmse_deg=rms(np.rad2deg(error[mask])),position_rmse_m=rms(position_error[mask]),
                           box_out_pct=float(100*np.mean(outside[mask])) if mask.any() else None,
                           area_relative_error_rms=rms(area[valid]/target-1),center_image_rms=rms(center[mask]))
    u=arrays['inputs'];du=np.diff(np.vstack([np.zeros(4),u]),axis=0)
    return dict(windows=windows,requested_final_beta_deg=shot.beta_deg,actual_final_beta_deg=float(np.rad2deg(actual_beta[-1])),
                max_bearing_error_deg=float(np.rad2deg(np.abs(error)).max()),input_delta_rms=np.sqrt(np.mean(du**2,axis=0)).tolist() if len(du) else None,
                acceleration_command_change_rate_rms_mps3=rms(np.linalg.norm(du[:,:3],axis=1)/cfg['dt']),
                yaw_command_change_rate_rms_rad_s2=rms(du[:,3]/cfg['dt']),common_area_target=target,
                scope='Actual car-frame bearing from atan2(r_y,-r_x), wrapped error against requested beta at each physical sample. Truth-based reference velocity is diagnostic only, never controller input. Transition windows are fixed t6..12 with2s command preview; step uses finite transport feedforward. Steady initial poses differ by requested shot.')


def design_checks(cfg):
    output={};cv_checks={};t=np.arange(0,18.002,.002);geometry=reference_geometry(cfg)
    for route in ROUTES:
        car=car_trajectory(len(t),.002,route);omega=0. if route=='straight' else 4/18
        accel=np.column_stack([-omega*car[:,4],omega*car[:,3],np.zeros(len(t))])
        output[route]={}
        for name,shot in SHOTS.items():
            r=pattern_reference(car,t,shot,**geometry,yaw_rate=omega,yaw_acceleration=0.,car_acceleration=accel)
            a=r['acceleration'];force=a+[0,0,9.81]
            record=dict(max_reference_speed_mps=float(np.linalg.norm(r['velocity'],axis=1).max()),max_reference_acceleration_mps2=float(np.linalg.norm(a,axis=1).max()),
                        max_absolute_acceleration_components=np.abs(a).max(axis=0).tolist(),max_reference_force_N=float(np.linalg.norm(force,axis=1).max()),
                        max_reference_tilt_deg=float(np.rad2deg(np.arctan2(np.linalg.norm(force[:,:2],axis=1),force[:,2])).max()),
                        max_nominal_yaw_rate_rad_s=float(np.abs(omega-r['beta_dot']).max()),
                        max_relative_speed_mps=float((12*np.abs(r['beta_dot'])).max()),
                        max_relative_acceleration_mps2=float((12*np.sqrt(r['beta_ddot']**2+r['beta_dot']**4)).max()),
                        pose_discontinuity=(name=='step'),position_jump_m=float(24*np.sin(np.pi/12)) if name=='step' else 0.)
            assert record['max_reference_speed_mps']<15 and max(record['max_absolute_acceleration_components'])<6 and record['max_reference_tilt_deg']<35 and record['max_reference_force_N']<25
            output[route][name]=record
        cv_checks[route]={}
        for name,shot in SHOTS.items():
            velocities=[];accelerations=[]
            for row in car[::50][:-1]:
                k=len(velocities);tt=(k+np.arange(cfg['horizon']+1))*cfg['dt'];future=np.tile(row,(len(tt),1));future[:,:3]+=np.arange(len(tt))[:,None]*cfg['dt']*row[3:6]
                ref=pattern_reference(future,tt,shot,**geometry);assert np.all(ref['car_yaw_rate']==0)
                velocities.append(ref['velocity']);accelerations.append(ref['acceleration'])
            cv_checks[route][name]=dict(max_speed_mps=float(np.linalg.norm(np.concatenate(velocities),axis=1).max()),max_acceleration_mps2=float(np.linalg.norm(np.concatenate(accelerations),axis=1).max()),car_predicted_yaw_rate=0.)
    return dict(analytic_true_route_offline_design=output,current_cv_forecast_reference_checks=cv_checks,scope='Analytic true route is used only for offline design, separately from CV forecast checks. Neither proves closed-loop dynamic feasibility. Step position jumps; finite derivatives describe each side, not a physically realizable delta transition.')


def prepare(output):
    cfg=json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text());checks=design_checks(cfg)
    output.mkdir(parents=True,exist_ok=False)
    rows=[dict(route=route,shot=name,schedule=shot.to_dict(),path=f'{route}/{name}',config=case_config(cfg,route,shot)) for route in ROUTES for name,shot in SHOTS.items()]
    sources=base.manifest(cfg)['source_sha256']
    for f in ['scripts/run_pattern_study.py','scripts/run_application_alignment.py','configs/framing_inner_loop_smooth_torque.json']:sources[f]=hashlib.sha256((ROOT/f).read_bytes()).hexdigest()
    frozen={}
    for archive in ['application-alignment-20261208','schedule-blocking-20261208']:
        root=ROOT/'results'/archive
        for f in [root/'protocol.json',root/'audit.json',*root.glob('*/*/summary.json'),*root.glob('*/*/trajectory.npz')]:frozen[str(f.relative_to(ROOT))]=hashlib.sha256(f.read_bytes()).hexdigest()
    protocol=dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),conditions=10,rows=rows,source_sha256=sources,frozen_previous_archives_sha256=frozen,
                  reference='Car-center frame [-rho cos(beta),rho sin(beta),h],rho12m,h12tan25deg. Analytic full velocity chain rule using only supplied forecast velocities/headings and operator schedule. CurrentCV heading rate0. Same fixed reference cost family, no preferred-region tether or yaw-equals-car penalty. Common rear area target; image_area weight0.',
                  transitions='Step at6s uses finite transport feedforward beta_dot=0, no differentiated position impulse. Quintic6..12s uses analytic beta_dot/beta_ddot. Both schedules fully known over2s horizon; motion before6s is permitted, not an unknown-command response.',
                  initialization='Steady cases start at their own nominal shot positions, level look-at yaw; translational velocity equals current car velocity,bodyomega0,yawref=initialyaw,last applied input=hover. Turning is nominal startup, not equilibrium. Transition pair shares identical rear initial state. No pose/yaw overwrites after initialization.',
                  scope='Ten filming-task conditions, currentCV, zero prescribed computation latency,100ms update,18s. No new delay/solver/physical/weight changes. Separate optical quality, actual2ms margins, requested bearing/position and input change. Keep failures; no tuning after first results.',design_checks=checks)
    for f in sources:
        dest=output/'source_snapshot'/f;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/f,dest)
    (output/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')


def verify(p):
    for f,h in {**p['source_sha256'],**p['frozen_previous_archives_sha256']}.items():assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest()==h,f


def execute(output,route):
    p=json.loads((output/'protocol.json').read_text());verify(p);full=0
    for row in [r for r in p['rows'] if r['route']==route]:
        out=output/row['path'];out.mkdir(parents=True,exist_ok=False);cfg=row['config'];shot=ShotSchedule(**row['schedule'])
        m,logs,a,comm=timing.simulate(cfg,'current_state_cv',0,controller_for(cfg,shot),'B')
        m.update(controller='framing_fixed',pattern=row['shot'],pattern_metrics=evaluate_pattern(a,cfg,shot),timing_scope='Zero prescribed computation latency,100ms update. Known operator schedule; currentCV vehicle prediction.')
        report=base.manifest(cfg);report.update(results=[m],study_source_sha256=p['source_sha256'],protocol_sha256=hashlib.sha256((output/'protocol.json').read_bytes()).hexdigest())
        np.savez_compressed(out/'trajectory.npz',**a)
        for name,value in [('summary',report),('decisions',logs),('communication',comm)]: (out/f'{name}.json').write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
        full+=m['completed'];verify(p);print(f'{row["path"]}: {m["executed_steps"]}/180',flush=True)
    return 0 if full==5 else 2


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True);parser.add_argument('--prepare',action='store_true');parser.add_argument('--route',choices=ROUTES);args=parser.parse_args()
    if args.prepare:prepare(args.output)
    elif args.route:raise SystemExit(execute(args.output,args.route))
    else:parser.error('Choose prepare or route')
