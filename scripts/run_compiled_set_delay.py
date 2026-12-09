"""Four matched closed-loop backend regressions; no change to execution model."""
import argparse,contextlib,hashlib,json,shutil,sys,time
from pathlib import Path
import casadi as ca
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
import run_set_delay as baseline
from forecast_execution import simulate
from run_turning_diagnosis import causal_channel
from run_set_objective_study import windows
from profile_set_runtime import clean,dump,sha,environment
from shared_jit_backend import attach
from benchmark_shared_jit import solver_of,KEYS
CACHE=ROOT/'results/shared-jit-profile-20261209'


def verify(p):
    baseline.verify(p)
    for row in p['compiled_libraries'].values():
        for name in ['library','validated_backend','generated_source']:
            assert sha(ROOT/row[name])==row[name+'_sha256'],row[name]


def prepare(out):
    original=ROOT/'results/set-delay-20261209';old=json.loads((original/'protocol.json').read_text());baseline.verify(old)
    proven=json.loads((CACHE/'validation.json').read_text());assert proven['all32_original_acceptance_passed'] and proven['all_entries_bitwise_equal']
    sources=dict(old['source_sha256'])
    for name in ['scripts/run_compiled_set_delay.py','tools/shared_jit_backend.py','tools/benchmark_shared_jit.py','tools/benchmark_set_jit.py','tools/profile_set_runtime.py','tools/guarded_shared_jit_compile.py']:
        sources[name]=sha(ROOT/name)
    prior=dict(old['frozen_previous_sha256'])
    for file in [original/'protocol.json',original/'audit.json',original/'validation.json',CACHE/'summary.json']+[original/row['path']/n for row in old['rows'] for n in ['summary.json','decisions.json','communication.json','trajectory.npz']]:prior[str(file.relative_to(ROOT))]=sha(file)
    libraries={}
    for mode in ['region','region_area']:
        d=CACHE/'build'/mode;proof=json.loads((d/'validated-backend.json').read_text());assert proof['passed'] and proof['points']==8
        entry={}
        for name,file in [('library',d/'callbacks.dylib'),('validated_backend',d/'validated-backend.json'),('generated_source',d/'callbacks.c')]:entry[name]=str(file.relative_to(ROOT));entry[name+'_sha256']=sha(file)
        assert entry['library_sha256']==proof['library_sha256'];libraries[mode]=entry
    p=dict(old,source_sha256=sources,frozen_previous_sha256=prior,compiled_libraries=libraries,matched_baseline=str(original.relative_to(ROOT)),
        scope='Four matched18s closedloops:twoexistingroutes x region/region_area x200ms. Only runtime derivativesbackend changes;original model,cost,bounds,initial,causalCTRV,hold/warm/blocks/coldretry/acceptance/stop unchanged. No newmechanism/tuning/defaultchange/realtimeclaim.',
        backend='Original expanded f/g with prevalidated compiled exact grad_f/jac_g/hess_lag callbacks. No automatic compilation. Per-case library/source hashes;configuration-probe reads actual External functions. Each Opti.solve attempt rechecks held External function objects and forbids solver reconfiguration;actual callback counts/stats saved. Same backend on cold retries.',
        timing_measurement='perf_counter_ns. packet_to_solution_return starts current channel.predict and ends controller.solve return:includes forecast,feedback,waiting propagation,warmshift,parameter/guesssetup,solve/validation and inseparable pre-solve event assembly. Excludes post-return hold-vs-plan diagnostics,post-solve event serialization,plant stepping,final evaluation and file I/O. No logging-time subtraction. controller_total and rawOpti attempt times also saved. Hash/cacheload/construction/probe separate;firstiteration included and separated fromwarm. Probe doesnot prewarm actualOpti.solve. Prescribed simulated200ms independentofelapsedtime.',
        comparison='Use matched commonphysicalprefix if partial;full coverage separately. Completion,whole-carFOV,center/commonarea,preferred/outer,commands,allactual2ms margins,fullcost/dynamics residuals;dense freshreintegration plus original independentaudit. Log maximum trajectory/input differences,diagnostic agreement threshold1e-5 in each nativeSI scalar unit (position,velocity,angles,bodyrate,yawref,input);not a safety tolerance or solvergate change. Different nonlinear trajectory/local solution is preserved,not tuned away.',
        startup='Prebuilt libraries reused;no compiler in closedloop. Constructor/configurationprobe outside episode;firstsolve lazysetup included infirstiteration pipeline. Initialhover andapply schedule unchanged. No warmup solve or artificial realtimeclock.')
    verify(p);out.mkdir(parents=True,exist_ok=False);dump(out/'protocol.json',p)
    for f in sources:
        destination=out/'source_snapshot'/f;destination.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/f,destination)


class TimedChannel:
    def __init__(self,channel):self.channel=channel;self.current=None
    def predict(self,step,current):
        start=time.perf_counter_ns();value=self.channel.predict(step,current)
        self.current=dict(step=step,packet_start_ns=start,forecast_ms=(time.perf_counter_ns()-start)/1e6)
        return value


@contextlib.contextmanager
def runtime_records(c,channel,options,records):
    original_solve=c.solve;opti_solve=ca.Opti.solve;setter=ca.Opti.solver;stats=ca.Opti.stats;active=None
    def configuration_check():
        kinds={name:options[name].class_name() for name in ['grad_f','jac_g','hess_lag']}
        assert all(kind=='External' for kind in kinds.values())
        return kinds
    def locked_solver(obj,*args,**kw):
        if obj is c.opti:raise RuntimeError('Compiled controller solver configuration is frozen')
        return setter(obj,*args,**kw)
    def timed_opti(obj,*args,**kw):
        if obj is not c.opti:return opti_solve(obj,*args,**kw)
        assert active is not None;classes=configuration_check();start=time.perf_counter_ns();error=None
        try:return opti_solve(obj,*args,**kw)
        except BaseException as e:error=repr(e);raise
        finally:
            elapsed=(time.perf_counter_ns()-start)/1e6
            try:raw=stats(obj)
            except RuntimeError:raw={}
            active['attempts'].append(dict(backend_classes=classes,configuration_locked=True,raw_opti_ms=elapsed,error=error,raw_stats=clean(raw)))
    def timed_controller(*args,**kwargs):
        nonlocal active
        assert channel.current is not None;start=time.perf_counter_ns()
        active=dict(step=channel.current['step'],forecast_ms=channel.current['forecast_ms'],attempts=[]);accepted=False;error=None
        try:
            solution=original_solve(*args,**kwargs);accepted=solution.diagnostics['accepted'];return solution
        except BaseException as e:error=repr(e);raise
        finally:
            end=time.perf_counter_ns();active.update(accepted=accepted,error=error,controller_total_ms=(end-start)/1e6,packet_to_solution_return_ms=(end-channel.current['packet_start_ns'])/1e6)
            records.append(active);active=None
    c.solve=timed_controller;ca.Opti.solve=timed_opti;ca.Opti.solver=locked_solver
    try:yield
    finally:c.solve=original_solve;ca.Opti.solve=opti_solve;ca.Opti.solver=setter


def execute(out,route,mode):
    p=json.loads((out/'protocol.json').read_text());verify(p);row=next(r for r in p['rows'] if r['route']==route and r['mode']==mode);cfg=row['config'];directory=out/row['path'];directory.mkdir(parents=True,exist_ok=False)
    before=environment();start=time.perf_counter_ns();c=baseline.controller_for(cfg,mode);constructor=(time.perf_counter_ns()-start)/1e6
    start=time.perf_counter_ns();options=attach(c,ROOT/p['compiled_libraries'][mode]['library']);load_ms=(time.perf_counter_ns()-start)/1e6
    start=time.perf_counter_ns();solver,closure=solver_of(c);probe_ms=(time.perf_counter_ns()-start)/1e6
    classes={k:solver.get_function(k).class_name() for k in KEYS};assert all(classes[k]=='External' for k in KEYS[2:])
    channel=TimedChannel(causal_channel(cfg['horizon']+2,cfg['dt']));records=[]
    with runtime_records(c,channel,options,records):m,events,a,comm=simulate(cfg,'current_state_cv',2,c,'B',forecast_channel=channel)
    assert [r['step'] for r in records]==[e['step'] for e in events]
    a['selected_bearing_rad']=np.arctan2(a['framing_relative_position'][:,1],-a['framing_relative_position'][:,0])
    m.update(controller='framing_'+mode,information_mode='causal_ctrv',set_objective_windows=windows(a,cfg),relative_velocity_regularizer=True,input_block_steps=2,input_blocks=c.input_blocks,runtime_backend='compiled_exact_shared_MX_derivatives',timing_scope=p['timing_measurement'])
    report=baseline.base.manifest(cfg);report.update(results=[m],study_source_sha256=p['source_sha256'],protocol_sha256=sha(out/'protocol.json'),effective_forecast_settings=p['effective_forecast_settings'],compiled_backend=p['compiled_libraries'][mode])
    np.savez_compressed(directory/'trajectory.npz',**a)
    for name,value in [('summary',report),('decisions',events),('communication',comm),('runtime',dict(controller_constructor_ms=constructor,library_load_and_option_setup_ms=load_ms,configuration_probe_ms=probe_ms,actual_probe_classes=classes,requests=records,scope=p['timing_measurement'],environment_before=before,environment_after=environment()))]:dump(directory/f'{name}.json',value)
    verify(p);print(route,mode,m['executed_steps'],m['applied_updates'],flush=True)
    return 0 if m['completed'] else 2


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--prepare',action='store_true');p.add_argument('--route',choices=['smooth_lane_change','speed_weave']);p.add_argument('--mode',choices=['region','region_area']);a=p.parse_args()
    if a.prepare:prepare(a.output.resolve())
    else:raise SystemExit(execute(a.output.resolve(),a.route,a.mode))
