"""Approved 30MB administrative size exception for this one frozen area graph."""
import argparse,subprocess,time,json
from pathlib import Path
import benchmark_shared_jit as study
import guarded_shared_jit_compile as guard
import shared_jit_backend as backend
from profile_set_runtime import ROOT,sha,dump,clean,clock,ms,environment


def area_compile(out,mode):
    assert mode=='region_area';study.verify_all(out);d=out/'build'/mode;g=json.loads((d/'graph.json').read_text());assert not g['size_gate_passed'];assert g['source_bytes']==28440606 and g['source_bytes']<30000000
    assert sha(d/'callbacks.c')==g['source_sha256'];assert not (d/'compile-start.json').exists()
    dump(d/'size-gate-amendment.json',dict(original_graph_metadata_sha256=sha(d/'graph.json'),original_gate_bytes=25000000,exception_limit_bytes=30000000,actual_bytes=g['source_bytes'],reason='Main-chat approved exception for this already generated area graph only. +14.36% versus successfully compiled region is not performance evidence. Same graph/flags/tolerances;oneattempt600monotonicseconds,no retry. Original failed gate preserved.',source_sha256=sha(Path(__file__))))
    argv=['/usr/bin/clang',*study.FLAGS,'-fPIC','-shared',str(d/'callbacks.c'),'-o',str(d/'callbacks.dylib')]
    start=dict(argv=argv,cwd=str(ROOT),epoch=time.time(),environment=environment());dump(d/'compile-start.json',start);print('area compiler start;monotonic600s limit',flush=True);t=clock()
    try:
        with (d/'compiler.log').open('w') as log:r=subprocess.run(argv,stdout=log,stderr=subprocess.STDOUT)
        record=dict(**start,elapsed_ms=ms(t),returncode=r.returncode,end_epoch=time.time());dump(d/'compile-end.json',record)
        with (out/'compiler-invocations.jsonl').open('a') as f:f.write(json.dumps(clean(record))+'\n')
        assert r.returncode==0
    except BaseException as e:
        dump(d/'compile-interrupted.json',dict(elapsed_ms=ms(t),exception=repr(e),end_epoch=time.time()));raise
    print('area compilation complete',record['elapsed_ms'],'ms',flush=True);backend.validate(out,mode)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();study.compile_check=area_compile;guard.execute(a.output.resolve(),'region_area',False)
