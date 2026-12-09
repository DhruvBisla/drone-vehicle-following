"""Four rear-shot CV/CTRV comparisons with the frozen200ms execution package."""
import argparse,hashlib,json,shutil
from datetime import datetime,timezone
from pathlib import Path
import numpy as np
import run_tracking_experiment as base
from forecast_execution import simulate
from run_forecast_transfer import ROUTES,MODES
from run_turning_diagnosis import causal_channel
from run_pattern_study import evaluate_pattern,ShotSchedule
from drone_following.pattern_schedule_mpc import PatternScheduleMPCController
ROOT=Path(__file__).resolve().parents[1]
DELAY=2


def controller_for(cfg,block=DELAY):
    settings=dict(cfg['tracking_mpc'],**cfg['framing_mpc'])
    settings.update(visibility_target='box',following_objective='fixed')
    settings['weights']=dict(settings['weights'],image_area=0.)
    return PatternScheduleMPCController(cfg['horizon'],cfg['dt'],cfg['constraint_tolerance'],
                                        shot_schedule=ShotSchedule(),input_block_steps=block,**settings)


def make_channel(mode,cfg,delay=DELAY):
    n=cfg['horizon']+delay
    if mode=='current_cv':return base.information_prediction('current_state_cv',n,cfg['dt'],cfg['communication'])
    if mode=='causal_ctrv':return causal_channel(n,cfg['dt'])
    raise ValueError('Unknown mode')


def verify(p):
    for f,h in {**p['source_sha256'],**p['frozen_previous_sha256']}.items():
        assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest()==h,f


def prepare(out):
    prior=ROOT/'results/forecast-transfer-20261208';old=json.loads((prior/'protocol.json').read_text())
    audit=json.loads((prior/'audit.json').read_text());assert audit['recorded']==4 and audit['passed_data_integrity']
    sources=dict(old['source_sha256'])
    for f in ['src/drone_following/schedule_mpc.py','src/drone_following/pattern_schedule_mpc.py','scripts/run_forecast_delay.py']:
        sources[f]=hashlib.sha256((ROOT/f).read_bytes()).hexdigest()
    frozen=dict(old['frozen_previous_sha256'])
    for f in [prior/name for name in ['protocol.json','audit.json','validation.json']]+[prior/r['path']/name for r in old['rows'] for name in ['summary.json','decisions.json','communication.json','trajectory.npz']]:
        frozen[str(f.relative_to(ROOT))]=hashlib.sha256(f.read_bytes()).hexdigest()
    rows=[dict(r,delay_steps=2,input_block_steps=2,arm='B') for r in old['rows']]
    p=dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),conditions=4,rows=rows,source_sha256=sources,frozen_previous_sha256=frozen,
           context_archive=str(prior.relative_to(ROOT)),
           freeze='Within200ms compare only coherent CV vs causal CTRV; same rear shot,initial rule,13state predictor,physical plant,weights,bounds,N20,dt0.1,18s. B application alignment,physical warm shift andq2 blocking common. Added equalities reduce feasible input sequences relative to zero-delay context.',
           effective_forecast_settings=dict(publish_every_steps=1,delay_steps=0,drop_probability=0,message_age_at_submission_s=0,computation_delay_steps=2,computation_delay_s=.2,update_period_s=.2,input_block_steps=2,forecast_horizon_steps=22,causal_bootstrap_rate_rad_s=0),
           cfg_override='Retained cfg communication/info fields are provenance; explicitly injected channel has immediate pub1/no loss. Result mode identifies effective forecast.',
           timing='Physics evolves2ms under old held input while pending. Initial hover[0,.2). Submit steps0,2,...176; apply2,4,...178. Poll messages every100ms; freeze23 states fromsubmit tosubmit+2.2s, slice[2:23] for21 states startingapplication. Pending plans never read later feedback/messages. No extra tail solve.',
           warm='Previous/new application origins differ2 stages; external all-array shift1 plus core shift1. Terminal repeat; no projection. Real held input is slew reference;finally restore memory even on failure. q2 blocks[0,2),...,[18,20) for all4 inputchannels.',
           waiting='Independent20ms waiting prediction/error/margin diagnostic; actualhard bounds checked2ms throughout wait/afterapply. Waiting constraints are not added to NLP. Fresh replay must match observed states.',
           evaluation='Primarywithin200ms CVvsCTRV,full/startup0<=t<4/continuation4<=t<=18. Common-prefix metrics ifpartial; full observed metrics separately. Previouszero-delay archivecontext only:latency,updatecadence,andblocking change together,not isolated latency.',
           scope='Fourfinite previously used varying-speed/curvature routes×rearforecast cases; no oracle,otherdelay,tuning,new mechanism or default change. Freeze all outcomes before demo; actual NPZ only for later demo.')
    verify(p);out.mkdir(parents=True,exist_ok=False)
    for f in sources:
        dest=out/'source_snapshot'/f;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/f,dest)
    (out/'protocol.json').write_text(json.dumps(p,indent=2)+'\n')


def execute(out,route,mode):
    p=json.loads((out/'protocol.json').read_text());verify(p)
    r=next(r for r in p['rows'] if r['route']==route and r['mode']==mode);cfg=r['config'];directory=out/r['path'];directory.mkdir(parents=True,exist_ok=False)
    controller=controller_for(cfg)
    m,events,a,comm=simulate(cfg,'current_state_cv',DELAY,controller,'B',forecast_channel=make_channel(mode,cfg))
    m.update(controller='framing_fixed',information_mode=mode,pattern='rear',pattern_metrics=evaluate_pattern(a,cfg,ShotSchedule()),
             input_block_steps=DELAY,input_blocks=controller.input_blocks,
             timing_scope='200ms prescribed compute wait,200ms update period,B application alignment and physical warm shift,q2 blocked future inputs. True plant holds old action during waiting. Offline solver walltime not simulationdelay; not realtime validation.')
    report=base.manifest(cfg);report.update(results=[m],study_source_sha256=p['source_sha256'],protocol_sha256=hashlib.sha256((out/'protocol.json').read_bytes()).hexdigest(),effective_forecast_settings=p['effective_forecast_settings'])
    np.savez_compressed(directory/'trajectory.npz',**a)
    for name,value in [('summary',report),('decisions',events),('communication',comm)]:(directory/f'{name}.json').write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
    verify(p);print(route,mode,m['executed_steps'],m['applied_updates'],flush=True)
    return 0 if m['completed'] else 2


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--prepare',action='store_true');p.add_argument('--route',choices=ROUTES);p.add_argument('--mode',choices=MODES);a=p.parse_args()
    if a.prepare:prepare(a.output)
    elif a.route and a.mode:raise SystemExit(execute(a.output,a.route,a.mode))
    else:p.error('Choose prepare or route/mode')
