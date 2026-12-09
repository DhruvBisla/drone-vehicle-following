"""Four short packaging smokes in a minimal source tree,not a research matrix."""
import argparse,hashlib,json,os,shutil,subprocess,tempfile,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()


def main(out):
    assert not out.exists();out.mkdir(parents=True)
    tree=Path(tempfile.mkdtemp(prefix='c231a-standalone-smoke-'))
    for name in ['src','scripts','models','configs']:shutil.copytree(ROOT/name,tree/name,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
    for name in ['pyproject.toml','uv.lock','setup.sh']:shutil.copy2(ROOT/name,tree/name)
    assert not (tree/'results').exists() and not list(tree.rglob('*.dylib')) and not list(tree.rglob('*.c'))
    env=dict(os.environ,PYTHONPATH=str(tree/'src'),MPLCONFIGDIR=str(tree/'.cache/matplotlib'))
    command=[str(ROOT/'.venv/bin/python'),str(tree/'scripts/run_set_based.py')];records=[]
    for delay,archive in [(0,'set-objective-20261209'),(200,'set-delay-20261209')]:
        for objective in ['region','region_area']:
            relative=f'outputs/smoke-{objective}-{delay}';argv=command+['--output',relative,'--route','smooth_lane_change','--objective',objective,'--delay-ms',str(delay),'--duration','0.6'];t=time.perf_counter_ns();r=subprocess.run(argv,cwd='/private/tmp',env=env,capture_output=True,text=True)
            record=dict(objective=objective,delay_ms=delay,command=argv,returncode=r.returncode,elapsed_ms=(time.perf_counter_ns()-t)/1e6,stdout=r.stdout,stderr=r.stderr)
            (out/f'{objective}-{delay}.log').write_text(r.stdout+'\nSTDERR\n'+r.stderr)
            assert r.returncode==0,record
            result=tree/relative
            for name in ['protocol.json','summary.json','decisions.json','communication.json','trajectory.npz']:assert (result/name).is_file(),name
            summary=json.loads((result/'summary.json').read_text())['results'][0];assert summary['completed'] and summary['executed_steps']==6
            a=np.load(result/'trajectory.npz');old=np.load(ROOT/'results'/archive/'smooth_lane_change'/objective/'trajectory.npz');differences={}
            for key in ['drone','car','inputs','euler_rpy_rad','angular_velocity_body_rad_s','yaw_reference_rad']:
                value=a[key];reference=old[key][:len(value)];np.testing.assert_allclose(value,reference,atol=1e-10,rtol=0);differences[key]=float(np.max(np.abs(value-reference)))
            record.update(completed=True,executed_steps=6,archived_physical_prefix_max_differences=differences,result_files={f.name:sha(f) for f in result.iterdir() if f.is_file()})
            shutil.copytree(result,out/f'{objective}-{delay}');records.append(record)
    # Cheap immutable-output errors; neither invokes a solve.
    existing=tree/'outputs/smoke-region-0';before={str(f.relative_to(existing)):sha(f) for f in existing.rglob('*') if f.is_file()}
    errors=[]
    for destination in [existing,existing/'nested']:
        r=subprocess.run(command+['--prepare-only','--output',str(destination)],cwd='/private/tmp',env=env,capture_output=True,text=True);assert r.returncode!=0
        after={str(f.relative_to(existing)):sha(f) for f in existing.rglob('*') if f.is_file()};assert before==after
        errors.append(dict(output=str(destination),rejected=True,unchanged=True,returncode=r.returncode,stderr=r.stderr))
    assert not (existing/'nested').exists()
    # Default output is also rooted in the minimal checkout,not invocation cwd.
    r=subprocess.run(command+['--prepare-only'],cwd='/private/tmp',env=env,capture_output=True,text=True);assert r.returncode==0
    default=json.loads(r.stdout);assert Path(default['protocol']).resolve().is_relative_to((tree/'outputs/set-based').resolve())
    report=dict(passed=True,scope='4x0.6s software-packaging checks,no researchmatrix;not fresh dependency install. Existing locked interpreter/dependencies used with a minimal source checkout,without historicalresults/generatedC/dylib. Allphysical prefixes match archived implementation.',minimal_tree=str(tree),working_directory='/private/tmp',records=records,error_paths=errors,default_output=default,source_sha256={f:sha(ROOT/f) for f in ['scripts/run_set_based.py','configs/set_based_tracking.json','docs/run-set-based.md','setup.sh','pyproject.toml','uv.lock','tools/check_set_based_entry.py']})
    (out/'validation.json').write_text(json.dumps(report,indent=2)+'\n');print('Passed four minimal-source smokes and immutable-output checks')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();main(a.output.resolve())
