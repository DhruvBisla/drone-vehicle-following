"""Administrative monotonic resource guard for the unchanged shared-MX candidate."""
import argparse,json,os,signal,subprocess,time,shutil
from pathlib import Path
import benchmark_shared_jit as study
from profile_set_runtime import dump,sha,ROOT
ORIGINAL_RUN=subprocess.run


def execute(out,mode,corrective):
    study.verify_all(out);d=out/'build'/mode;graph=json.loads((d/'graph.json').read_text());assert sha(d/'callbacks.c')==graph['source_sha256']
    if corrective:
        assert mode=='region' and (d/'compile-interrupted.json').exists() and not (d/'attempt-1').exists()
        old=json.loads((d/'compile-interrupted.json').read_text());assert old['elapsed_ms']<600000
        archive=d/'attempt-1';archive.mkdir()
        for name in ['compile-start.json','compile-interrupted.json','compiler.log']:
            if (d/name).exists():shutil.move(str(d/name),str(archive/name))
        if (out/'region-preflight.log').exists():shutil.copy2(out/'region-preflight.log',archive/'preflight.log')
    amendment=dict(approved_scope='Same MX candidate; one corrective region attempt after calendar-clock premature interruption. Monotonic600s group-managed compile. Area receives same resource guard,onefirstattempt. No graph/flags/solveroptions/cost/model change.',original_protocol_sha256=sha(out/'protocol.json'),mode=mode,corrective=corrective,graph_source_sha256=sha(d/'callbacks.c'),guard_source_sha256=sha(Path(__file__)),clocks={k:str(time.get_clock_info(k)) for k in ['time','perf_counter','monotonic']},prior_attempt_ms=63892.141375 if corrective else None)
    dump(d/'monotonic-amendment.json',amendment)
    def guarded_run(argv,**kwargs):
        if not isinstance(argv,list) or argv[0]!='/usr/bin/clang':return ORIGINAL_RUN(argv,**kwargs)
        start=time.perf_counter_ns();process=subprocess.Popen(argv,start_new_session=True,**kwargs);result=None;failure=None
        dump(d/'monotonic-compiler-start.json',dict(perf_counter_ns=start,compiler_pid=process.pid,process_group=process.pid,argv=argv,deadline_seconds=600,clock=str(time.get_clock_info('perf_counter'))))
        try:
            result=process.wait(timeout=600)
            return subprocess.CompletedProcess(argv,result)
        except BaseException as error:
            failure=repr(error)
            try:os.killpg(process.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            try:process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=3)
            raise
        finally:
            end=time.perf_counter_ns();dump(d/'monotonic-compiler-end.json',dict(perf_counter_start_ns=start,perf_counter_end_ns=end,elapsed_ms=(end-start)/1e6,returncode=process.returncode,failure=failure,clock=str(time.get_clock_info('perf_counter'))))
    subprocess.run=guarded_run
    try:study.compile_check(out,mode)
    finally:subprocess.run=ORIGINAL_RUN
    assert sha(d/'callbacks.c')==graph['source_sha256'];study.verify_all(out)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--mode',choices=['region','region_area'],required=True);p.add_argument('--corrective',action='store_true');a=p.parse_args();execute(a.output.resolve(),a.mode,corrective=a.corrective)
