"""Recover completed smoke evidence after a verification-only macOS path alias bug."""
import json,os,shutil,subprocess,sys
from pathlib import Path
import numpy as np
from check_set_based_entry import ROOT,sha
out=ROOT/'results/standalone-entry-20261209'
helper=ROOT/'tools/check_set_based_entry.py'
if not (out/'checker-before-path-fix.py').exists():shutil.copy2(helper,out/'checker-before-path-fix.py')
old="Path(default['protocol']).is_relative_to(tree/'outputs/set-based')"
new="Path(default['protocol']).resolve().is_relative_to((tree/'outputs/set-based').resolve())"
s=helper.read_text();assert old in s or new in s
helper.write_text(s.replace(old,new))
records=[];trees=set()
for delay,archive in [(0,'set-objective-20261209'),(200,'set-delay-20261209')]:
    for objective in ['region','region_area']:
        d=out/f'{objective}-{delay}';log=(out/f'{objective}-{delay}.log').read_text()
        reported=next(json.loads(l) for l in log.splitlines() if l.startswith('{"output"'))
        tree=Path(reported['output']).parents[1].resolve();trees.add(tree)
        assert reported['completed'] and reported['executed_steps']==6
        m=json.loads((d/'summary.json').read_text())['results'][0];assert m['completed'] and m['executed_steps']==6
        a=np.load(d/'trajectory.npz');b=np.load(ROOT/'results'/archive/'smooth_lane_change'/objective/'trajectory.npz');diff={}
        for k in ['drone','car','inputs','euler_rpy_rad','angular_velocity_body_rad_s','yaw_reference_rad']:
            v=a[k];w=b[k][:len(v)];np.testing.assert_allclose(v,w,rtol=0,atol=1e-10);diff[k]=float(np.max(np.abs(v-w)))
        for k,h in json.loads((d/'protocol.json').read_text())['source_sha256'].items():assert sha(tree/k)==h,k
        records.append(dict(objective=objective,delay_ms=delay,completed=True,executed_steps=6,archived_physical_prefix_max_differences=diff,elapsed_ms=None,elapsed_note='Original subprocess elapsed not persisted before checker failure;not reconstructed from wallclock.',files={f.name:sha(f) for f in d.iterdir() if f.is_file()}))
assert len(trees)==1;tree=trees.pop();assert not (tree/'results').exists() and not list(tree.rglob('*.dylib')) and not list(tree.rglob('*.c'))
env=dict(os.environ,PYTHONPATH=str(tree/'src'),MPLCONFIGDIR=str(tree/'.cache/matplotlib'))
command=[str(ROOT/'.venv/bin/python'),str(tree/'scripts/run_set_based.py')];existing=tree/'outputs/smoke-region-0';before={str(f.relative_to(existing)):sha(f) for f in existing.rglob('*') if f.is_file()};errors=[]
for dest in [existing,existing/'nested']:
    r=subprocess.run(command+['--prepare-only','--output',str(dest)],cwd='/private/tmp',env=env,capture_output=True,text=True);assert r.returncode!=0
    assert before=={str(f.relative_to(existing)):sha(f) for f in existing.rglob('*') if f.is_file()}
    errors.append(dict(output=str(dest),rejected=True,unchanged=True,returncode=r.returncode,stderr=r.stderr))
r=subprocess.run(command+['--prepare-only'],cwd='/private/tmp',env=env,capture_output=True,text=True);assert r.returncode==0
v=json.loads(r.stdout);assert Path(v['protocol']).resolve().is_relative_to((tree/'outputs/set-based').resolve())
report=dict(passed=True,records=records,error_paths=errors,default_output=v,minimal_tree=str(tree),scope='Four existing completed0.6s smokes revalidated;no simulation rerun. Existing installed dependencies,not fresh dependency install. Minimal tree contains no archives/generatedC/library.',correction='Final original checker compared /var vs /private/var without resolving macOS aliases;product and allfour simulations passed. Original log/checker retained;fix onlypathcomparison. Cheapprepare/errorchecks repeated.',source_sha256={str(f.relative_to(ROOT)):sha(f) for f in [helper,Path(__file__),ROOT/'scripts/run_set_based.py',ROOT/'configs/set_based_tracking.json',ROOT/'docs/run-set-based.md',ROOT/'setup.sh',ROOT/'pyproject.toml',ROOT/'uv.lock']})
(out/'validation.json').write_text(json.dumps(report,indent=2)+'\n');print('Recovered four completed smokes; no solver rerun')
