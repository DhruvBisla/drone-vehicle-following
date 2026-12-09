"""Read only one known compiler and its direct descendants through libproc."""
import argparse,ctypes as C,json,time
from pathlib import Path
class Usage(C.Structure):
    _fields_=[('uuid',C.c_ubyte*16)]+[(n,C.c_uint64) for n in ['user_time','system_time','pkg_idle_wkups','interrupt_wkups','pageins','wired_size','resident_size','phys_footprint','proc_start_abstime','proc_exit_abstime']]
def inspect(directory):
    start=json.loads((directory/'monotonic-compiler-start.json').read_text());lib=C.CDLL('/usr/lib/libproc.dylib',use_errno=True)
    lib.proc_pid_rusage.argtypes=[C.c_int,C.c_int,C.c_void_p];lib.proc_pid_rusage.restype=C.c_int
    lib.proc_listchildpids.argtypes=[C.c_int,C.c_void_p,C.c_int];lib.proc_listchildpids.restype=C.c_int
    pending=[start['compiler_pid']];seen=set();rows=[]
    while pending:
        pid=pending.pop()
        if pid in seen:continue
        seen.add(pid);u=Usage();rc=lib.proc_pid_rusage(pid,0,C.byref(u));buf=(C.c_int*64)();count=lib.proc_listchildpids(pid,buf,C.sizeof(buf));children=[v for v in buf if v>0] if count>=0 else []
        rows.append(dict(pid=pid,usage_returncode=rc,usage={n:getattr(u,n) for n,_ in Usage._fields_[1:]} if rc==0 else None,child_list_returncode=count,children=children));pending.extend(children)
    r=dict(monotonic_elapsed_s=(time.perf_counter_ns()-start['perf_counter_ns'])/1e9,scope='Only recorded compilerPID and descendants;libproc usage v0;CPU counters raw,not interpreted as seconds',processes=rows)
    with (directory/'descendant-rusage.jsonl').open('a') as f:f.write(json.dumps(r)+'\n')
    print(json.dumps(r,indent=2))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('directory',type=Path);a=p.parse_args();inspect(a.directory)
