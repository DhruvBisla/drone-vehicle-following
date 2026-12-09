"""Exact shared-MX derivative callbacks, opt-in frozen-problem benchmark.
Generate from actual MX IPOPT callbacks; compile once per objective; inject the
validated external gradient/Jacobian/Lagrangian-Hessian into otherwise original
expanded IPOPT/Opti stack. No controls are executed.
"""
from profile_set_runtime import *
import benchmark_set_jit as harness
import subprocess
PROFILE=ROOT/'results/runtime-profile-20261209'
FLAGS=['-O3','-fno-fast-math','-ffp-contract=off']
KEYS=['nlp_f','nlp_g','nlp_grad_f','nlp_jac_g','nlp_hess_l']
TOLS={'f':(1e-10,1e-10),'g':(1e-10,1e-10),'grad':(1e-9,1e-10),'jac':(1e-9,1e-10),'hess_l':(1e-8,1e-9)}
ORIGINAL_IPOPT=dict(print_level=0,max_iter=250,mu_strategy='adaptive')


def solver_of(c):
    closure=c.opti.to_function('construct_only',[c.opti.x,c.opti.p],[c.opti.x])
    solver=next(f for f in closure.find_functions() if f.class_name()=='IpoptInterface')
    assert all(solver.has_function(k) for k in KEYS)
    return solver,closure


def prepare(out):
    old=json.loads((PROFILE/'protocol.json').read_text());verify(old)
    out.mkdir(parents=True,exist_ok=False)
    hashes={str(Path(__file__).relative_to(ROOT)):sha(Path(__file__)),'tools/benchmark_set_jit.py':sha(ROOT/'tools/benchmark_set_jit.py')}
    for part in ['candidate','sentinel']:
        d=out/part;d.mkdir();p={**old,'harness_sha256':{**old['harness_sha256'],**hashes}}
        if part=='sentinel':p['trials']=[r for r in old['trials'] if r['submission_step']==140 and r['repeat']==0];p['planned_requests']=4
        p['scope']='Frozen original instrumented software pipeline. Candidate uses compiled exact shared-MX grad/Jac/Hessian callbacks; f/g and IPOPT remain expanded original. Backend construction separate; compiled library reused per objective. Four first-use +24 warm candidate, four separate nonJIT t14 sentinels.'
        dump(d/'protocol.json',p)
    p=dict(created_utc=datetime.now(timezone.utc).isoformat(),profile=str(PROFILE.relative_to(ROOT)),profile_manifest_sha256=sha(PROFILE/'validation.json'),source_sha256=hashes,frozen_numerical_source_sha256=old['frozen_numerical_source_sha256'],flags=FLAGS,compiler=subprocess.check_output(['/usr/bin/clang','--version'],text=True),environment=environment(),derivative_tolerances_abs_rel=TOLS,
       scope='Stage1 region only graph/code generation and size gate. Stage2 single region compile,then all8 region points validated on actual injected IPOPT backend. Report result before area/benchmark. Stage3 area generation/compile/check plus original8x3warm+4firstuse and at most4nonJITsentinels. No closedloop/directblock/retuning.',
       graph='Same original Opti f/g; generate exact callbacks using expand=False solely in generator to preserve nested MX calls. CodeGenerator adds actual nlp_f/g/grad_f/jac_g/hess_l from solver.get_function. No SX.expand on full horizon. Candidate solver keeps original expand=True and f/g, overrides only grad_f,jac_g,hess_l with verified ca.external functions from generated library. Original max_iter250,adaptive mu,exact Hessian,acceptance1e-4 unchanged.',
       compile_limits=dict(max_source_bytes=25000000,max_compile_seconds=600,policy='Single compiler. Stop before compilation if source>=25MB (conservative graph-size gate,not feasibility proof). Use original command-session interrupt at10min; do not rely on cross-session kill. Record actual start/end in logs. No automatic flag changes/retries.'),
       validation='All16 archived points:8warm x0+8accepted with corresponding p. Read functions back from actual candidate solver; grad/Jac/Hessian must be External. Compare f,g,gradient,Jacobian,full symmetric Hessian reconstructed from native upper triangle,against original expanded backend. lambda=.1sin(1+j),sigma1,not archived duals; finite,shape,sparsity and abs+rel tests. Check derivative callback auxiliary f/g outputs too. No candidate solve untilallpassed.',
       cache='One no-cache native library compilation per objective. Each fresh controller reuses validated library; load/construction,firstsolve,warm reported separately. OS dynamic-loader caches uncontrolled. Compare steady timings with oldreference,never equate library-reuse startup with no-cache compilation.',
       ordering='Region graph -> regioncompile/check -> report -> area graph/compile/check -> four candidate controllers original case order,0once,t4x3,t14x3 -> four t14nonJITsentinels. Everycall restores original archive memory,never last repeat solution. Singleprocess notsystemidle.',interpretation='Exact representation/backend change,not model approximation. Nonconvex results may differ; retain allsolutions/errors/failures. Per8casepairedmedian/p95 and deadlinecounts are descriptive smallsample,not realtimeguarantee.')
    dump(out/'protocol.json',p);shutil.copy2(__file__,out/Path(__file__).name)


def verify_all(out):
    p=json.loads((out/'protocol.json').read_text())
    for f,h in {**p['source_sha256'],**p['frozen_numerical_source_sha256']}.items():assert sha(ROOT/f)==h,f
    assert sha(PROFILE/'validation.json')==p['profile_manifest_sha256'];verify(json.loads((PROFILE/'protocol.json').read_text()))
    return p


def graph(out,mode):
    p=verify_all(out);base=json.loads((PROFILE/'protocol.json').read_text());spec=next(s for s in base['rows'] if s['mode']==mode)
    d=out/'build'/mode;d.mkdir(parents=True,exist_ok=False);t=clock();c=controller_for(spec['config'],mode)
    c.opti.solver('ipopt',dict(print_time=False,expand=False),ORIGINAL_IPOPT);solver,closure=solver_of(c)
    funcs={k:solver.get_function(k) for k in KEYS}
    metadata={k:dict(class_name=f.class_name(),inputs=f.name_in(),outputs=f.name_out(),input_shapes=[f.size_in(i) for i in range(f.n_in())],outputs_detail=[dict(shape=f.size_out(i),nnz=f.nnz_out(i)) for i in range(f.n_out())]) for k,f in funcs.items()}
    cg=ca.CodeGenerator('callbacks.c',{'with_header':True})
    for f in funcs.values():cg.add(f)
    cg.generate(str(d)+'/');size=(d/'callbacks.c').stat().st_size
    code=(d/'callbacks.c').read_text();shared=sorted({v.name() for f in funcs.values() for v in f.find_functions()})
    r=dict(mode=mode,generation_ms=ms(t),source_bytes=size,source_sha256=sha(d/'callbacks.c'),header_sha256=sha(d/'callbacks.h'),shape=dict(nx=c.opti.nx,ng=c.opti.ng,np=c.opti.np),callbacks=metadata,shared_function_names=shared,generated_static_function_definitions=code.count('static int casadi_f'),size_gate_passed=size<p['compile_limits']['max_source_bytes'],generator_expand=False,candidate_expand=True)
    dump(d/'graph.json',r);assert r['size_gate_passed'],'Source too large; stop before compilation'
    print(mode,'source bytes',size,'generation ms',r['generation_ms'],'shared functions',len(shared),flush=True)


def callback_values(solver,x,p,lm):
    f=solver.get_function('nlp_f')(x,p);g=solver.get_function('nlp_g')(x,p)
    ff,grad=solver.get_function('nlp_grad_f')(x,p);gg,jac=solver.get_function('nlp_jac_g')(x,p)
    upper=solver.get_function('nlp_hess_l')(x,p,1.,lm)
    full=upper+upper.T-ca.diag(ca.diag(upper))
    return dict(f=f,g=g,grad=grad,jac=jac,hess_l=full),dict(f=ff,g=gg)


def check_values(a,b,tols):
    result={}
    for name in tols:
        x,y=a[name],b[name];assert x.sparsity()==y.sparsity(),name
        xv=np.asarray(x.nonzeros());yv=np.asarray(y.nonzeros());assert np.isfinite(xv).all() and np.isfinite(yv).all(),name
        at,rt=tols[name];diff=np.abs(xv-yv);norm=diff/(at+rt*np.maximum(np.abs(xv),np.abs(yv)))
        result[name]=dict(max_abs_difference=float(np.max(diff,initial=0)),max_scaled_error=float(np.max(norm,initial=0)),nnz=x.nnz(),shape=x.shape,finite=True,sparsity_identical=True)
        assert np.all(norm<=1),(name,result[name])
    return result


def attach(c,lib):
    opts=dict(print_time=False,expand=True)
    for option,key in [('grad_f','nlp_grad_f'),('jac_g','nlp_jac_g'),('hess_l','nlp_hess_l')]:opts[option]=ca.external(key,str(lib))
    c.opti.solver('ipopt',opts,ORIGINAL_IPOPT)
    return opts


def compile_check(out,mode):
    p=verify_all(out);d=out/'build'/mode;graphmeta=json.loads((d/'graph.json').read_text());assert graphmeta['size_gate_passed'] and sha(d/'callbacks.c')==graphmeta['source_sha256']
    assert not (d/'compile-start.json').exists(),'Do not repeat compilation'
    lib=d/'callbacks.dylib';argv=['/usr/bin/clang',*FLAGS,'-fPIC','-shared',str(d/'callbacks.c'),'-o',str(lib)]
    start=dict(argv=argv,cwd=str(ROOT),epoch=time.time(),environment=environment());dump(d/'compile-start.json',start);print('compiler start',mode,start['epoch'],flush=True)
    t=clock()
    try:
        with (d/'compiler.log').open('w') as log:result=subprocess.run(argv,stdout=log,stderr=subprocess.STDOUT)
        r=dict(**start,elapsed_ms=ms(t),returncode=result.returncode,end_epoch=time.time());dump(d/'compile-end.json',r)
        with (out/'compiler-invocations.jsonl').open('a') as f:f.write(json.dumps(clean(r))+'\n')
        assert result.returncode==0 and lib.exists()
    except BaseException as e:
        dump(d/'compile-interrupted.json',dict(elapsed_ms=ms(t),exception=repr(e),end_epoch=time.time()));raise
    print('compiler complete',mode,r['elapsed_ms'],'ms',flush=True)
    base=json.loads((PROFILE/'protocol.json').read_text());spec=next(s for s in base['rows'] if s['mode']==mode)
    ref=controller_for(spec['config'],mode);reference,refclosure=solver_of(ref)
    candidate=controller_for(spec['config'],mode);attach(candidate,lib);actual,closure=solver_of(candidate)
    classes={k:actual.get_function(k).class_name() for k in KEYS};assert all(classes[k]=='External' for k in KEYS[2:]),classes
    pack=ca.Function('pack',[ref.X,ref.U,ref.slack,ref.region_slack,ref.outer_slack],[ref.opti.x]);records=[]
    for i,trial in enumerate(base['trials']):
        if trial['mode']!=mode or trial['kind']!='warm_frozen' or trial['repeat']!=0:continue
        directory=PROFILE/f'trial-{i:02d}';entry=np.load(directory/'entered-0.npz');solution=np.load(directory/'solution.npz');accepted=np.asarray(pack(*[solution[k] for k in ['X','U','common','preferred','outer']])).ravel()
        for point,x in [('x0',entry['x0']),('accepted',accepted)]:
            lm=.1*np.sin(1+np.arange(ref.opti.ng));a,auxa=callback_values(reference,x,entry['p'],lm);b,auxb=callback_values(actual,x,entry['p'],lm)
            checks=check_values(a,b,TOLS);aux=check_values({k:a[k] for k in ['f','g']},auxb,{k:TOLS[k] for k in ['f','g']})
            records.append(dict(case=trial['case'],submission_step=trial['submission_step'],point=point,checks=checks,auxiliary_outputs=aux))
            dump(d/'preflight-progress.json',records)
    assert len(records)==8
    # Persist exactly the library tested through actual solver callbacks.
    dump(d/'validated-backend.json',dict(mode=mode,library_sha256=sha(lib),source_sha256=sha(d/'callbacks.c'),points=8,passed=True,actual_solver_callback_classes=classes,records=records,compile_ms=r['elapsed_ms']))
    print('actual solver derivative check passed',mode,'8 points',flush=True)


def benchmark(out):
    verify_all(out);allrecords=[]
    for mode in ['region','region_area']:
        d=out/'build'/mode;v=json.loads((d/'validated-backend.json').read_text());assert v['passed'] and sha(d/'callbacks.dylib')==v['library_sha256'];allrecords+=v['records']
    dump(out/'derivative-preflight.json',dict(passed=True,points=16,records=allrecords,actual_solver_backend_verified=True))
    for part in ['candidate','sentinel']:
        directory=out/part;setups=[]
        def factory(cfg,mode):
            t=clock();c=controller_for(cfg,mode);constructor=ms(t);lib=out/'build'/mode/'callbacks.dylib'
            if part=='candidate':attach(c,lib)
            t=clock();solver,closure=solver_of(c);setup=ms(t);classes={k:solver.get_function(k).class_name() for k in KEYS}
            if part=='candidate':assert all(classes[k]=='External' for k in KEYS[2:])
            setups.append(dict(mode=mode,constructor_ms=constructor,backend_construction_ms=setup,reuses_prevalidated_library=part=='candidate',library_sha256=sha(lib) if part=='candidate' else None,callback_classes=classes,environment=environment()))
            dump(directory/'backend-setup.json',setups);return c
        harness.controller_for=factory;harness.run_requests(directory)
        original=json.loads((PROFILE/'results.json').read_text())['records'];data=json.loads((directory/'results.json').read_text())
        for i,r in enumerate(data['records']):
            match=next(t for t in original if all(t[k]==r[k] for k in ['case','submission_step','repeat']))
            a=np.load(directory/f'trial-{i:02d}'/'entered-0.npz');b=np.load(PROFILE/f"trial-{match['order']:02d}"/'entered-0.npz')
            for key in ['x0','p','lam_g0']:np.testing.assert_array_equal(a[key],b[key])
        dump(directory/'entry-validation.json',dict(all_entries_bitwise_equal_to_profile=True,requests=len(data['records'])))
    verify_all(out)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--phase',choices=['prepare','graph','compile-check','benchmark'],required=True);p.add_argument('--mode',choices=['region','region_area'],default='region');a=p.parse_args();out=a.output.resolve()
    if a.phase=='prepare':prepare(out)
    elif a.phase=='graph':graph(out,a.mode)
    elif a.phase=='compile-check':compile_check(out,a.mode)
    else:benchmark(out)
