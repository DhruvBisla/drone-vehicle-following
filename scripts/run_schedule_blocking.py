"""One frozen eight-condition application-relative move-blocking ablation."""
import argparse, hashlib, json, shutil
from copy import deepcopy
from datetime import datetime,timezone
from pathlib import Path
import numpy as np
import run_application_alignment as alignment
import run_tracking_experiment as base
from drone_following.schedule_mpc import ScheduleMPCController
ROOT=Path(__file__).resolve().parents[1]


def controller_for(cfg,block):
    settings=dict(cfg['tracking_mpc'],**cfg['framing_mpc'])
    settings.update(visibility_target='box',following_objective='region')
    settings['weights']=dict(settings['weights'],image_area=0.)
    return ScheduleMPCController(cfg['horizon'],cfg['dt'],cfg['constraint_tolerance'],input_block_steps=block,**settings)


def prepare(output):
    baseline=ROOT/'results/application-alignment-20261208'
    original=json.loads((baseline/'protocol.json').read_text());audit=json.loads((baseline/'audit.json').read_text())
    assert audit['recorded']==18 and audit['passed_data_integrity']
    output.mkdir(parents=True,exist_ok=False);sources=dict(original['source_sha256'])
    for f in ['src/drone_following/schedule_mpc.py','scripts/run_schedule_blocking.py']:
        sources[f]=hashlib.sha256((ROOT/f).read_bytes()).hexdigest()
    rows=[dict(mode=mode,arm=arm,delay_steps=d,path=f'{mode}/{arm}-delay-{d}',input_block_steps=d)
          for d in [3,2] for mode in alignment.MODES for arm in ['B','C']]
    hashes={}
    for row in rows:
        for name in ['summary.json','decisions.json','trajectory.npz','communication.json']:
            key=f'{row["path"]}/{name}';hashes[key]=hashlib.sha256((baseline/key).read_bytes()).hexdigest()
    protocol=dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),conditions=8,rows=rows,config=original['config'],
                  modes=list(alignment.MODES),source_sha256=sources,baseline_archive=str(baseline.relative_to(ROOT)),baseline_data_sha256=hashes,
                  intervention='Opt-in equalities U[:,k]=U[:,floor(k/d)*d] for every100ms stage, both B/C. All four channels. N20 d3 final block18..19; d2 final18..19. d1 adds no graph constraints. Physical bounds, stage/terminal costs, weights and hard plant remain fixed, but admissible input sequences form a reduced subset. This is not an unchanged-constraints comparison.',
                  timing='Reuse the exact frozen alignment.simulate with an injected controller; submission/application/communication/omega/yawref/waiting/slew semantics unchanged. Blocks start at the application-relative plan origin for B and C.',
                  warm_start='Same all-array physical-time shift q=d including terminal-column repeat. A whole-block d-stage advance preserves blocked U including truncated horizon tail. No warm projection or additional solver tuning. Parent cold retry and full opti.g residual gate unchanged; new equalities are included in that gate.',
                  order='Four300ms cases first, then four200ms. Separate workers by mode; all eight listed before running. No retuning based on first results.',
                  acceptance='Report all full/partial records, accepted-block equalities, replay2ms actual state margins including waiting, visibility/area/tracking, solve walltime and matched common-prefix quality. Completion alone is not safety. After this single intervention freeze course results, even for negative findings.')
    for f in sources:
        d=output/'source_snapshot'/f;d.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/f,d)
    (output/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')


def verify(protocol):
    for f,h in protocol['source_sha256'].items():assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest()==h,f
    for f,h in protocol['baseline_data_sha256'].items():assert hashlib.sha256((ROOT/protocol['baseline_archive']/f).read_bytes()).hexdigest()==h,f


def execute(output,mode,delay):
    protocol=json.loads((output/'protocol.json').read_text());verify(protocol);full=0
    rows=[r for r in protocol['rows'] if r['mode']==mode and r['delay_steps']==delay]
    assert len(rows)==2
    for row in rows:
        out=output/row['path'];out.mkdir(parents=True,exist_ok=False)
        cfg=deepcopy(protocol['config']);cfg['information_modes']=[mode]
        controller=controller_for(cfg,row['input_block_steps'])
        m,events,arrays,comm=alignment.simulate(cfg,mode,delay,controller,row['arm'])
        m.update(input_block_steps=delay,input_blocks=controller.input_blocks)
        report=base.manifest(cfg)
        report['source_sha256']['src/drone_following/schedule_mpc.py']=protocol['source_sha256']['src/drone_following/schedule_mpc.py']
        report.update(study_source_sha256=protocol['source_sha256'],results=[m],protocol_sha256=hashlib.sha256((output/'protocol.json').read_bytes()).hexdigest())
        np.savez_compressed(out/'trajectory.npz',**arrays)
        for name,value in [('summary',report),('decisions',events),('communication',comm)]:
            (out/f'{name}.json').write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
        print(f'{row["path"]}: {m["executed_steps"]}/180 intervals, {m["applied_updates"]} updates',flush=True)
        verify(protocol);full+=m['completed']
    return 0 if full==len(rows) else 2


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--prepare',action='store_true')
    p.add_argument('--mode',choices=alignment.MODES);p.add_argument('--delay',type=int,choices=[2,3]);a=p.parse_args()
    if a.prepare:prepare(a.output)
    elif a.mode and a.delay:raise SystemExit(execute(a.output,a.mode,a.delay))
    else:p.error('Choose prepare, or mode and delay')
