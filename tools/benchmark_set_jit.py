"""Opt-in exact-derivative JIT frozen-problem study; never executes controls.
run_requests preserves the serial-profile pipeline and instrumentation; only the
planned-count constant is generalized. Controller factory supplies backend.
"""
from profile_set_runtime import *
import subprocess
PROFILE=ROOT/'results/runtime-profile-20261209'
BASE_FACTORY=controller_for
FLAGS=['-O3','-fno-fast-math','-ffp-contract=off']
TOLERANCES={'f':(1e-10,1e-10),'g':(1e-10,1e-10),'grad':(1e-9,1e-10),'jac':(1e-9,1e-10),'hess_l':(1e-8,1e-9)}


def jit_options(build):
    return dict(jit=True,compiler='shell',jit_cleanup=False,jit_name='exact_callbacks',jit_temp_suffix=True,
                jit_options=dict(compiler=str(build.parent.parent/'clang-wrapper.py'),linker=str(build.parent.parent/'clang-wrapper.py'),flags=FLAGS,cleanup=False,temp_suffix=True,verbose=True))


def setup_factory(out,backend):
    global controller_for
    setups=[]
    def factory(cfg,mode):
        build=out.parent/'build'/f'{backend}-{len(setups)}';build.mkdir(parents=True,exist_ok=False)
        t=clock();c=BASE_FACTORY(cfg,mode);constructor=ms(t)
        if backend=='jit':
            c.opti.solver('ipopt',dict(print_time=False,expand=True,**jit_options(build)),dict(print_level=0,max_iter=250,mu_strategy='adaptive'))
        # Construct backend without invoking any optimizer. This permits exactly
        # four warm non-JIT sentinel calls, and measures JIT setup separately.
        old=Path.cwd();os.chdir(build)
        try:
            t=clock();unused=c.opti.to_function('construct_without_solve',[c.opti.x,c.opti.p],[c.opti.x]);setup=ms(t)
        finally:os.chdir(old)
        try:c.opti.stats();raise AssertionError('Unexpected solved state')
        except RuntimeError:pass
        setups.append(dict(mode=mode,backend=backend,constructor_ms=constructor,backend_construction_ms=setup,build=str(build.relative_to(ROOT)),nx=c.opti.nx,ng=c.opti.ng,np=c.opti.np,environment=environment()))
        dump(out/'backend-setup.json',setups)
        return c
    controller_for=factory


def prepare(out):
    old=json.loads((PROFILE/'protocol.json').read_text());verify(old)
    validation=json.loads((PROFILE/'validation.json').read_text())
    for f,h in validation['artifact_sha256'].items():assert sha(PROFILE/f)==h,f
    out.mkdir(parents=True,exist_ok=False)
    wrapper=out/'clang-wrapper.py'
    wrapper.write_text('#!'+sys.executable+'\n'+"import json,os,subprocess,sys,time\nfrom pathlib import Path\nt=time.perf_counter_ns()\nr=subprocess.run(['/usr/bin/clang',*sys.argv[1:]])\nwith (Path(__file__).parent/'compiler-invocations.jsonl').open('a') as f:f.write(json.dumps(dict(argv=['/usr/bin/clang',*sys.argv[1:]],cwd=os.getcwd(),elapsed_ms=(time.perf_counter_ns()-t)/1e6,returncode=r.returncode))+'\\n')\nsys.exit(r.returncode)\n")
    wrapper.chmod(0o755)
    # Explicitly emitted compiler wrapper remains part of frozen provenance.
    source={'tools/benchmark_set_jit.py':sha(Path(__file__)),str(wrapper.relative_to(ROOT)):sha(wrapper)}
    common={**old,'harness_sha256':{**old['harness_sha256'],**source}}
    for name in ['candidate','sentinel']:
        d=out/name;d.mkdir();p=dict(common)
        if name=='sentinel':p['trials']=[v for v in old['trials'] if v['submission_step']==140 and v['repeat']==0];p['planned_requests']=4
        p['scope']='Exact original solve/retry/acceptance; backend setup performed without solve and separately timed. '+('JIT 4 first-use plus 24 warm requests.' if name=='candidate' else 'Four non-JIT t14 sentinels; same entry, no added startup solves; first optimizer call after untimed backend construction.')
        dump(d/'protocol.json',p)
    p=dict(created_utc=datetime.now(timezone.utc).isoformat(),candidate_requests=28,warm_problems=8,warm_repeats=3,first_use_requests=4,nonjit_sentinels=4,source_sha256=source,profile_manifest_sha256=sha(PROFILE/'validation.json'),profile=str(PROFILE.relative_to(ROOT)),
      frozen_numerical_source_sha256=old['frozen_numerical_source_sha256'],flags=FLAGS,compiler=subprocess.check_output(['/usr/bin/clang','--version'],text=True),environment=environment(),
      derivative_tolerances_abs_rel=TOLERANCES,derivative_points='All8 unique warm x0 and archived accepted x, matching p. Same symbolic f/g,expanded exact gradients/Jacobians and full Lagrangian Hessian. lambda[j]=0.1*sin(1+j),sigma=1,not archived optimum duals. Compare finite,sparsity,shape and abs+rel elementwise tolerance before candidate solves.',
      setup='No compiler cache or compiler wrapper cache; unique per-controller build directories,random suffix; generated C/object/dylib retained. clang wrapper records actual compiler/linker command and duration. Backend to_function constructs but is never called,does not solve; original solve remains first optimizer call. Record constructor,backend/compile,first solve,warm separately. Process library caches uncontrolled.',
      ordering='Derivative preflight region then area; candidate four cases original order, each first0 then t4x3,t14x3. Then four non-JIT t14 sentinels in samecaseorder. Each restores original archive warm memory. Sentinels reported separately from oldreference,not replacement; ordering/thermal/load drift unisolated.',
      interpretation='Samef/g/exactHessian/IPOPToptions,tolerances/horizon/integration/physics/weights/acceptance unchanged. Numerical equivalence tests do not imply same nonconvex solution or closedloop. Report all differences/failures/threshold counts,per8casepairedmedians and smallsamplep95. No closedloop,no directblock,no tuning.')
    dump(out/'protocol.json',p);shutil.copy2(__file__,out/Path(__file__).name)


def preflight(out):
    p=json.loads((out/'protocol.json').read_text())
    for f,h in p['source_sha256'].items():assert sha(ROOT/f)==h
    base=json.loads((PROFILE/'protocol.json').read_text());verify(base);records=[]
    for mode in ['region','region_area']:
        spec=next(s for s in base['rows'] if s['mode']==mode);c=BASE_FACTORY(spec['config'],mode);o=c.opti
        lm=ca.MX.sym('lambda',o.ng);sf=ca.MX.sym('sigma');expr=[o.f,o.g,ca.gradient(o.f,o.x),ca.jacobian(o.g,o.x),ca.hessian(sf*o.f+ca.dot(lm,o.g),o.x)[0]]
        exact=ca.Function('derivatives',[o.x,o.p,lm,sf],expr).expand()
        pack=ca.Function('pack',[c.X,c.U,c.slack,c.region_slack,c.outer_slack],[o.x])
        build=out/'build'/('derivatives-'+mode);build.mkdir(parents=True,exist_ok=False);old=Path.cwd();os.chdir(build)
        try:
            t=clock();compiled=exact.expand('compiled_derivatives',jit_options(build));compile_ms=ms(t)
        finally:os.chdir(old)
        for j,name in enumerate(TOLERANCES):assert exact.sparsity_out(j)==compiled.sparsity_out(j),name
        for idx,trial in enumerate(base['trials']):
            if trial['mode']!=mode or trial['kind']!='warm_frozen' or trial['repeat']!=0:continue
            d=PROFILE/f'trial-{idx:02d}';entry=dict(np.load(d/'entered-0.npz'));sol=dict(np.load(d/'solution.npz'));accepted=np.asarray(pack(*[sol[k] for k in ['X','U','common','preferred','outer']])).ravel()
            for kind,x in [('x0',entry['x0']),('accepted',accepted)]:
                args=[x,entry['p'],.1*np.sin(1+np.arange(o.ng)),1.]
                ref=exact(*args);got=compiled(*args);checks={}
                for name,a,b in zip(TOLERANCES,ref,got):
                    av=np.asarray(a.nonzeros());bv=np.asarray(b.nonzeros());assert np.isfinite(av).all() and np.isfinite(bv).all();at,rt=TOLERANCES[name];diff=np.abs(av-bv);scaled=diff/(at+rt*np.maximum(np.abs(av),np.abs(bv)))
                    checks[name]=dict(max_abs_difference=float(np.max(diff,initial=0)),max_scaled_error=float(np.max(scaled,initial=0)),nnz=a.nnz(),shape=a.shape,finite=True,sparsity_identical=True)
                    assert np.all(scaled<=1),(mode,trial,kind,name,checks[name])
                records.append(dict(case=trial['case'],submission_step=trial['submission_step'],point=kind,checks=checks,derivative_construction_and_compile_ms=compile_ms))
                dump(out/'derivative-preflight-progress.json',records)
        print('derivative preflight passed',mode,flush=True)
    assert len(records)==16;dump(out/'derivative-preflight.json',dict(passed=True,points=16,records=records));verify(base)


def run_requests(out):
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
    verify(p);dump(out/'environment-after.json',environment());dump(out/'results.json',dict(planned=len(p['trials']),recorded=len(records),constructors=constructors,records=records,timer_pair_calibration_ns=timer_pair_ns,scope=p['scope']));assert len(records)==len(p['trials'])

def execute(out):
    assert json.loads((out/'derivative-preflight.json').read_text())['passed']
    for part,backend in [('candidate','jit'),('sentinel','nonjit')]:
        d=out/part;setup_factory(d,backend);run_requests(d)
        original=json.loads((PROFILE/'results.json').read_text())['records'];data=json.loads((d/'results.json').read_text())
        for i,r in enumerate(data['records']):
            match=next(t for t in original if all(t[k]==r[k] for k in ['case','submission_step','repeat']))
            a=np.load(d/f'trial-{i:02d}'/'entered-0.npz');b=np.load(PROFILE/f"trial-{match['order']:02d}"/'entered-0.npz')
            for k in ['x0','p','lam_g0']:np.testing.assert_array_equal(a[k],b[k])
        dump(d/'entry-validation.json',dict(all_entries_bitwise_equal_to_profile=True,requests=len(data['records'])))
    p=json.loads((out/'protocol.json').read_text())
    for f,h in {**p['source_sha256'],**p['frozen_numerical_source_sha256']}.items():assert sha(ROOT/f)==h


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);parser.add_argument('--phase',choices=['prepare','preflight','execute'],required=True);a=parser.parse_args();out=a.output.resolve()
    {'prepare':prepare,'preflight':preflight,'execute':execute}[a.phase](out)
