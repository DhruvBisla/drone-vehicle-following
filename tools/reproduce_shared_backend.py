"""Explicit research-cache builder using the corrected exact callback binding.
Requires the frozen runtime-profile archive; never runs from the standalone entry.
No automatic retry or fixed compile deadline. One objective per invocation.
"""
import argparse,json,shutil,subprocess,time
from pathlib import Path
from profile_set_runtime import ROOT,ca,controller_for,dump,sha,environment
import benchmark_shared_jit as study
from shared_jit_backend import validate

def graph(out,mode):
    study.verify_all(out);base=json.loads((study.PROFILE/'protocol.json').read_text());spec=next(s for s in base['rows'] if s['mode']==mode)
    d=out/'build'/mode;d.mkdir(parents=True,exist_ok=False);t=time.perf_counter_ns();c=controller_for(spec['config'],mode)
    c.opti.solver('ipopt',dict(print_time=False,expand=False),study.ORIGINAL_IPOPT);solver,closure=study.solver_of(c)
    funcs={k:solver.get_function(k) for k in study.KEYS};cg=ca.CodeGenerator('callbacks.c',{'with_header':True})
    for f in funcs.values():cg.add(f)
    cg.generate(str(d)+'/')
    r=dict(mode=mode,generation_ms=(time.perf_counter_ns()-t)/1e6,source_bytes=(d/'callbacks.c').stat().st_size,source_sha256=sha(d/'callbacks.c'),header_sha256=sha(d/'callbacks.h'),shape=dict(nx=c.opti.nx,ng=c.opti.ng,np=c.opti.np),generator_expand=False,candidate_expand=True)
    dump(d/'graph.json',r);print(json.dumps(r),flush=True)

def compile_validate(out,mode):
    study.verify_all(out);d=out/'build'/mode;g=json.loads((d/'graph.json').read_text());assert sha(d/'callbacks.c')==g['source_sha256']
    assert not (d/'compile-start.json').exists() and not (d/'callbacks.dylib').exists(),'Fresh build only;no automaticretry'
    argv=['/usr/bin/clang',*study.FLAGS,'-fPIC','-shared',str(d/'callbacks.c'),'-o',str(d/'callbacks.dylib')]
    start=time.perf_counter_ns();meta=dict(argv=argv,mode=mode,clock='perf_counter_ns monotonic',start_perf_counter_ns=start,environment=environment(),policy='Explicit single compiler;no fixed timeout. User can interrupt this foreground job. No fastmath or graph changes.')
    dump(d/'compile-start.json',meta)
    with (d/'compiler.log').open('w') as log:
        result=subprocess.run(argv,stdout=log,stderr=subprocess.STDOUT)
    end=time.perf_counter_ns();record=dict(meta,end_perf_counter_ns=end,elapsed_ms=(end-start)/1e6,returncode=result.returncode)
    dump(d/'compile-end.json',record)
    with (out/'compiler-invocations.jsonl').open('a') as f:f.write(json.dumps(record)+'\n')
    assert result.returncode==0;validate(out,mode)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True,type=Path);p.add_argument('--mode',choices=['region','region_area'],required=True);p.add_argument('--phase',choices=['graph','compile-validate'],required=True);a=p.parse_args();out=a.output.resolve()
    amendment=out/'reproduction-builder.json'
    if not amendment.exists():dump(amendment,dict(source_sha256=sha(Path(__file__)),policy='Supersedes historical size/time gates for this explicit reproduction;unchanged math/flags/tolerances. Actual Hessian option hess_lag binds nlp_hess_l. Build both objectives serially;validation16points before benchmark.'))
    if a.phase=='graph':graph(out,a.mode)
    else:compile_validate(out,a.mode)
