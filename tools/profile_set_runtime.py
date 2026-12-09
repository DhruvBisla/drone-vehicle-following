"""Frozen serial runtime diagnosis; no control execution or solver-option changes."""
import argparse,contextlib,hashlib,json,os,platform,resource,shutil,sys,time
from collections import defaultdict
from datetime import datetime,timezone
from pathlib import Path
import casadi as ca
import numpy as np
import mujoco
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'))
from run_set_delay import controller_for,verify as verify_archive
from run_turning_diagnosis import causal_channel
from run_application_alignment import propagate_hold,align_warm_memory,shift_columns
from drone_following.inner_loop_model import make_inner_loop_step
from drone_following.state import CarState,DroneState
from drone_following.target_geometry import car_box_corners
import drone_following.tracking_mpc as tracking
from drone_following.relative_velocity_mpc import RelativeVelocityMPCController


def clean(x):
    if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [clean(v) for v in x]
    if isinstance(x,np.ndarray):return clean(x.tolist())
    if isinstance(x,(np.integer,)):return int(x)
    if isinstance(x,(float,np.floating)):return float(x) if np.isfinite(x) else None
    return x


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def dump(path,x):path.write_text(json.dumps(clean(x),indent=2,allow_nan=False)+'\n')
def clock():return time.perf_counter_ns()
def ms(start):return (clock()-start)/1e6


def environment():
    usage=resource.getrusage(resource.RUSAGE_SELF)
    return dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),platform=platform.platform(),machine=platform.machine(),python=sys.version,numpy=np.__version__,casadi=ca.__version__,mujoco=mujoco.__version__,logical_cpu_count=os.cpu_count(),process_id=os.getpid(),load_average_1_5_15min=os.getloadavg(),thread_settings={k:os.environ.get(k) for k in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','VECLIB_MAXIMUM_THREADS','NUMEXPR_NUM_THREADS']},self_user_cpu_s=usage.ru_utime,self_system_cpu_s=usage.ru_stime,self_maxrss_native=usage.ru_maxrss,load_scope='One profiling process, no experiment/test workers launched. Aggregate system load only; other desktop activity is uncontrolled. Process inventory not available under current sandbox. No thread environment changes.')


def prepare(out):
    prior=ROOT/'results/set-delay-20261209';old=json.loads((prior/'protocol.json').read_text());verify_archive(old)
    inputs={str((prior/'protocol.json').relative_to(ROOT)):sha(prior/'protocol.json')};planned=[]
    for s in old['rows']:
        directory=prior/s['path'];e=json.loads((directory/'decisions.json').read_text())
        for name in ['summary.json','trajectory.npz','decisions.json','communication.json']:inputs[str((directory/name).relative_to(ROOT))]=sha(directory/name)
        for step,repeats in [(0,1),(40,3),(140,3)]:
            index=next(i for i,v in enumerate(e) if v['step']==step);event=e[index]
            assert event['solver']['accepted'] and 'recovery' not in event['solver']
            if index:
                prev=e[index-1];assert prev['solver']['accepted'] and 'recovery' not in prev['solver'] and prev['applied_step']==step and prev['plan_origin_step']==event['previous_plan_origin_step']
            for repeat in range(repeats):planned.append(dict(case=s['path'],route=s['route'],mode=s['mode'],submission_step=step,decision_index=index,repeat=repeat,kind='first_use' if step==0 else 'warm_frozen'))
    assert len(planned)==28
    p=dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),planned_requests=28,distinct_warm_problems=8,warm_repeats=3,startup_trials=4,case_order=[r['path'] for r in old['rows']],rows=old['rows'],trials=planned,archive=str(prior.relative_to(ROOT)),input_sha256=inputs,frozen_numerical_source_sha256=old['source_sha256'],harness_sha256={'tools/profile_set_runtime.py':sha(Path(__file__))},
        reconstruction='Each case fresh independent controller. First submission once, then t4 repeated3,t14 repeated3. Before EVERY request restore original immediately preceding accepted X/U/common/preferred/outer slacks,body feedback,held action,origins;original external1+core1 warm shift. No current solution as guess, no repeat-to-repeat propagation. First use keeps original cold initialization. No dual warm start introduced. Previous/current archive events have no retry.',
        timing='Constructor separately; independent first-use solve separately; warm distributions only24 calls/8selectedproblems. Current channel update,feedbackassembly,20ms heldpropagation,cropping,warmalignment,controller.solve and finally held-memory restoration timed as software pipeline to acceptedcommand readiness. NPZ reads,channel prefix rebuild,archive checks,instrumentation postprocessing,plotting and event/debughold serialization excluded. No hardware I/O or plant stepping.',
        instrumentation='Transparent wrappers preserve original function call order and solver options. At each opti.solve entry capture actual x0,p,lam_g initial; capture time measured separately and subtracted only in explicitly adjusted timings. Raw instrumented timers retained. Opti.solve/stats,OptiSol.value,OptiAdvanced.value,parameter/guess setters,validation,parent/subclass _solve_once timed. Extra rawstats collection occurs after pipeline. Timer/list append overhead calibrated but not silently corrected. Rawstats fields only; unexposed factorization unassigned.',
        scope='28 controller requests,expected28IPOPTcalls. Original cold-retry policy retained; if unexpected retry/failure occurs,save and stop remaining trials for review. No closedloop/control execution/options/thread/environment changes; no newmodel,weights,bounds or implementation optimization. Single process not whole-machine idle. Small selected sample,p95 not a tail guarantee.')
    out.mkdir(parents=True,exist_ok=False);dump(out/'protocol.json',p);shutil.copy2(__file__,out/'profile_set_runtime.py');dump(out/'environment-before.json',environment())


def verify(p):
    for f,h in {**p['input_sha256'],**p['frozen_numerical_source_sha256'],**p['harness_sha256']}.items():assert sha(ROOT/f)==h,f


class Instrument:
    def __init__(self):self.calls=defaultdict(list);self.entry=[];self.counter=0
    @contextlib.contextmanager
    def installed(self):
        saved=[]
        def wrap(cls,name,key,entry=False):
            original=getattr(cls,name);saved.append((cls,name,original))
            def timed(obj,*args,**kwargs):
                if entry:
                    start=clock()
                    # Captured at the real solve boundary; no change to parameters/guess.
                    x0=np.asarray(obj.debug.value(obj.x,obj.initial())).ravel();p=np.asarray(obj.debug.value(obj.p)).ravel();lam=np.asarray(obj.debug.value(obj.lam_g,obj.initial())).ravel()
                    self.entry.append(dict(x0=x0,p=p,lam_g0=lam,capture_ms=ms(start)));self.counter+=1
                start=clock()
                try:return original(obj,*args,**kwargs)
                finally:self.calls[key].append(ms(start))
            setattr(cls,name,timed)
        try:
            wrap(ca.Opti,'solve','opti_solve_ms',True);wrap(ca.Opti,'stats','opti_stats_ms')
            wrap(ca.Opti,'set_value','parameter_set_ms');wrap(ca.Opti,'set_initial','guess_set_ms')
            wrap(ca.OptiSol,'value','solution_value_ms');wrap(ca.OptiAdvanced,'value','advanced_value_ms')
            wrap(tracking.TrackingMPCController,'_solve_once','parent_once_ms');wrap(RelativeVelocityMPCController,'_solve_once','relative_once_ms')
            original=tracking.validate_solution
            def validate(*a,**kw):
                start=clock()
                try:return original(*a,**kw)
                finally:self.calls['validation_ms'].append(ms(start))
            saved.append((tracking,'validate_solution',original));tracking.validate_solution=validate
            yield
        finally:
            for cls,name,original in reversed(saved):setattr(cls,name,original)


def restore(c,a,events,index):
    if index==0:
        c.previous=None;c.previous_region=None;c.previous_outer=None;c.previous_braking=None
    else:
        d=events[index-1]['solver'];c.previous=(a['drone_predictions'][index-1].copy(),a['control_predictions'][index-1].copy(),np.asarray(d['prediction_common_slack']).copy())
        c.previous_region=np.asarray(d['prediction_region_slack_faces_m']).copy();c.previous_outer=np.asarray(d['prediction_outer_slack_faces_m']).copy();c.previous_braking=None
    c.last_action=np.array(events[index]['held_input']).copy()


def check_entry(c,entry,expected,car_plan,events,index,actual13,substep):
    event=events[index];saved=[]
    if index==0:
        X=np.tile(actual13[:,None],(1,c.n+1))
        for k in range(c.n):X[:,k+1]=np.asarray(c.predict_step(X[:,k],np.zeros(4))).ravel()
        values=[X,np.zeros((4,c.n)),np.zeros((3,c.n)),np.zeros((6,c.n)),np.zeros((6,c.n))]
    else:values=[shift_columns(v,2) for v in expected]
    reader=ca.Function('entered_variables',[c.opti.x],[c.X,c.U,c.slack,c.region_slack,c.outer_slack])
    for name,value,want in zip(['X','U','common','preferred','outer'],reader(entry['x0']),values):
        value=np.asarray(value);np.testing.assert_array_equal(value,want);saved.append((name,float(np.max(np.abs(value-want)))))
    np.testing.assert_array_equal(entry['lam_g0'],np.zeros_like(entry['lam_g0']))
    # All689 used parameters covered explicitly, rather than only selected refs.
    params=ca.Function('entered_parameters',[c.opti.p],[c.initial,c.car,c.corners,c.car_yaw,c.last_input,c.forecast_velocity,c.forecast_yaw_rate])
    plan=np.array([np.r_[s.position,s.velocity,s.yaw] for s in car_plan]);times=np.array([s.timestamp for s in car_plan]);rate=event['communication']['source_estimated_yaw_rate_rad_s']
    wants=[actual13,plan[:,:3].T,np.array([car_box_corners(s.position,s.yaw).ravel() for s in car_plan]).T,plan[:,6][None,:],np.array(event['held_input']),plan[:,3:6].T,np.full((1,c.n+1),rate)]
    assert sum(np.size(v) for v in wants)==c.opti.np
    deltas={}
    for name,value,want in zip(['initial','car','corners','car_yaw','last_input','velocity','yaw_rate'],params(entry['p']),wants):
        value=np.asarray(value).reshape(np.shape(want));np.testing.assert_allclose(value,want,rtol=0,atol=1e-11);deltas[name]=float(np.max(np.abs(value-want)))
    return dict(initial_guess_max_errors=dict(saved),parameter_max_errors=deltas,all_used_parameters_covered=True,dual_initial_zero=True,previous_archive_retry=False)


def execute(out):
    p=json.loads((out/'protocol.json').read_text());verify(p);assert not (out/'results.json').exists();prior=ROOT/p['archive'];records=[];constructors=[];order=0
    start=clock()
    for _ in range(10000):
        t=clock();elapsed=ms(t)
    timer_pair_ns=(clock()-start)/10000
    for spec in p['rows']:
        cfg=spec['config'];directory=prior/spec['path'];a=dict(np.load(directory/'trajectory.npz'));events=json.loads((directory/'decisions.json').read_text());comm=json.loads((directory/'communication.json').read_text())
        start=clock();c=controller_for(cfg,spec['mode']);constructor_ms=ms(start)
        start=clock();substep=make_inner_loop_step(dt=.02,substeps=1,torque_smoothing_Nm=cfg['tracking_mpc']['inner_loop_torque_smoothing_Nm']);substep_ms=ms(start)
        constructors.append(dict(case=spec['path'],controller_constructor_ms=constructor_ms,waiting_step_constructor_ms=substep_ms,nx=c.opti.nx,ng=c.opti.ng,np=c.opti.np,environment=environment()))
        for trial in [t for t in p['trials'] if t['case']==spec['path']]:
            index=trial['decision_index'];step=trial['submission_step'];event=events[index];restore(c,a,events,index)
            expected=[] if index==0 else [v.copy() for v in (*c.previous,c.previous_region,c.previous_outer)]
            # History is rebuilt outside the request latency; only current predict is timed.
            channel=causal_channel(cfg['horizon']+2,cfg['dt'])
            for k,row in enumerate(a['car'][:step]):channel.predict(k,CarState(k*.1,row[:3],row[3:6],row[6]))
            instrument=Instrument();timing={};source=a['car'][step];load_before=environment();result=None;error=None
            with instrument.installed():
                pipeline=clock();t=clock();prediction,message=channel.predict(step,CarState(step*.1,source[:3],source[3:6],source[6]));timing['channel_current_ms']=ms(t)
                t=clock();feedback=np.r_[a['drone'][step],a['euler_rpy_rad'][step,:2],a['angular_velocity_body_rad_s'][step],a['yaw_reference_rad'][step]];held=np.array(event['held_input']);timing['feedback_assembly_ms']=ms(t)
                t=clock();waiting=propagate_hold(feedback,held,2,substep);initial=waiting[-1];car_plan=prediction[2:23];timing['waiting_and_crop_ms']=ms(t)
                t=clock();extra=0 if index==0 else align_warm_memory(c,event['plan_origin_step']-event['previous_plan_origin_step']);c.last_action=held.copy();timing['warm_alignment_ms']=ms(t)
                t=clock()
                try:result=c.solve(DroneState(initial[:3],initial[3:6],initial[6]),car_plan,attitude_rpy=np.array([initial[7],initial[8],initial[6]]),body_angular_velocity=initial[9:12],yaw_reference=initial[12])
                except tracking.SolveFailure as failure:error=failure.diagnostics
                finally:c.last_action=held.copy()
                timing['controller_call_ms']=ms(t);timing['pipeline_instrumented_ms']=ms(pipeline)
            # All checks/serialization/raw-stat collection below are outside timing.
            rawstats=c.opti.stats();assert message==comm[step]==event['communication']
            np.testing.assert_array_equal(np.array([np.r_[s.position,s.velocity,s.yaw] for s in prediction]),event['frozen_car_forecast'])
            np.testing.assert_allclose(waiting,event['waiting_prediction_state13'],atol=1e-12,rtol=0)
            assert extra==event['warm_pre_shift_stages']
            captures=sum(v['capture_ms'] for v in instrument.entry);timing['entry_capture_ms']=captures;timing['pipeline_excluding_entry_capture_ms']=timing['pipeline_instrumented_ms']-captures
            timing.update({k:float(sum(v)) for k,v in instrument.calls.items()});timing['controller_excluding_entry_capture_ms']=timing['controller_call_ms']-captures
            checks=check_entry(c,instrument.entry[0],expected,car_plan,events,index,initial,substep)
            output=out/f'trial-{order:02d}';output.mkdir(exist_ok=False)
            for j,entry in enumerate(instrument.entry):np.savez_compressed(output/f'entered-{j}.npz',x0=entry['x0'],p=entry['p'],lam_g0=entry['lam_g0'])
            comparison=None
            if result is not None:
                actual=c.previous;d=result.diagnostics
                comparison=dict(action_max_difference=float(np.max(np.abs(result.action-np.asarray(event['action'])))),X_max_difference=float(np.max(np.abs(actual[0]-a['drone_predictions'][index]))),U_max_difference=float(np.max(np.abs(actual[1]-a['control_predictions'][index]))),common_slack_max_difference=float(np.max(np.abs(actual[2]-np.array(event['solver']['prediction_common_slack'])))),preferred_slack_max_difference=float(np.max(np.abs(c.previous_region-np.array(event['solver']['prediction_region_slack_faces_m'])))),outer_slack_max_difference=float(np.max(np.abs(c.previous_outer-np.array(event['solver']['prediction_outer_slack_faces_m'])))),objective_difference=float(d['objective_value']-event['solver']['objective_value']),constraint_residual=d['max_constraint_residual'],accepted=d['accepted'],recorded_solve_ms=d['solve_ms'],archived_concurrent_solve_ms=event['solver']['solve_ms'])
                np.savez_compressed(output/'solution.npz',X=actual[0],U=actual[1],common=actual[2],preferred=c.previous_region,outer=c.previous_outer)
            record=dict(order=order,**trial,timing=timing,call_counts={k:len(v) for k,v in instrument.calls.items()},raw_stats=rawstats,reconstruction=checks,comparison=comparison,error=error,opti_solve_calls=instrument.counter,environment_before=load_before,environment_after=environment())
            dump(output/'record.json',record);records.append(record);order+=1;print(spec['path'],step,trial['repeat'],'pipeline_ms',round(timing['pipeline_excluding_entry_capture_ms'],3),'iterations',rawstats.get('iter_count'),flush=True)
            if error is not None or instrument.counter!=1 or (result is not None and 'recovery' in result.diagnostics):
                dump(out/'partial-results.json',dict(records=records,constructors=constructors,stop='Unexpected failure/retry; preserve original policy, stop for review'));raise RuntimeError('Unexpected failure/retry')
    verify(p);dump(out/'environment-after.json',environment());dump(out/'results.json',dict(planned=28,recorded=len(records),constructors=constructors,records=records,timer_pair_calibration_ns=timer_pair_ns,scope=p['scope']));assert len(records)==28


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);parser.add_argument('--prepare',action='store_true');args=parser.parse_args()
    if args.prepare:prepare(args.output)
    else:execute(args.output)
