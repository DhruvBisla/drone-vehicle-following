"""User-authorized same-graph area compile after preexisting timeout, no time cap."""
from pathlib import Path
import argparse,json,os,signal,subprocess,time,shutil,resource
import area_shared_jit_compile as area
from profile_set_runtime import ROOT,sha,dump
ORIGINAL_RUN=subprocess.run


def execute(out):
    area.study.verify_all(out);d=out/'build/region_area';prior=json.loads((d/'monotonic-compiler-end.json').read_text());assert prior['failure'] and 'TimeoutExpired' in prior['failure'];assert not (d/'attempt-1').exists();assert (out/'user-resource-policy-amendment.json').exists()
    old=d/'attempt-1';old.mkdir()
    for name in ['compile-start.json','compile-interrupted.json','compile-end.json','compiler.log','monotonic-compiler-start.json','monotonic-compiler-end.json']:
        if (d/name).exists():shutil.move(str(d/name),str(old/name))
    shutil.copy2(out/'area-preflight.log',old/'preflight.log')
    dump(d/'uncapped-amendment.json',dict(authorization='User removed fixed compilation time/source-size caps;one samegraph/sameflags rerun after unavoidable preexisting timeout. Resource/response supervision retained,onecompiler,no newcandidate.',source_sha256=sha(Path(__file__)),graph_sha256=sha(d/'callbacks.c'),original_protocol_sha256=sha(out/'protocol.json'),timeout_seconds=None,clocks={k:str(time.get_clock_info(k)) for k in ['perf_counter','monotonic','time']}))
    def run(argv,**kwargs):
        if not isinstance(argv,list) or argv[0]!='/usr/bin/clang':return ORIGINAL_RUN(argv,**kwargs)
        start=time.perf_counter_ns();p=subprocess.Popen(argv,start_new_session=True,**kwargs);failure=None
        dump(d/'monotonic-compiler-start.json',dict(perf_counter_ns=start,compiler_pid=p.pid,argv=argv,deadline_seconds=None))
        try:
            while True:
                try:code=p.wait(timeout=30);break
                except subprocess.TimeoutExpired:
                    query=ORIGINAL_RUN(['/usr/bin/memory_pressure','-Q'],capture_output=True,text=True)
                    with (d/'uncapped-resource.jsonl').open('a') as f:f.write(json.dumps(dict(elapsed_s=(time.perf_counter_ns()-start)/1e9,compiler_running=p.poll() is None,memory_query=query.stdout,memory_query_returncode=query.returncode,rss='not directly available'))+'\n')
            return subprocess.CompletedProcess(argv,code)
        except BaseException as e:
            failure=repr(e)
            try:os.killpg(p.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            try:p.wait(timeout=3)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait(timeout=3)
            raise
        finally:
            end=time.perf_counter_ns();dump(d/'monotonic-compiler-end.json',dict(perf_counter_start_ns=start,perf_counter_end_ns=end,elapsed_ms=(end-start)/1e6,returncode=p.returncode,failure=failure,process_children_maxrss_native=resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss,rss_scope='Peak of this Python process children,includingresourcequery commands,not separately instrumented compilerRSS'))
    subprocess.run=run
    try:area.area_compile(out,'region_area')
    finally:subprocess.run=ORIGINAL_RUN

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();execute(a.output.resolve())
