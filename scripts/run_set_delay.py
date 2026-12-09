"""Four set-objective records under one prescribed200ms execution package."""
import argparse,hashlib,json,shutil
from datetime import datetime,timezone
from pathlib import Path
import numpy as np
import run_tracking_experiment as base
from forecast_execution import simulate
from run_set_objective_study import ROUTES,windows
from run_turning_diagnosis import causal_channel
from drone_following.relative_velocity_schedule_mpc import RelativeVelocityScheduleMPCController
ROOT=Path(__file__).resolve().parents[1]
MODES=['region','region_area'];DELAY=2


def controller_for(cfg,mode,block=DELAY):
    if mode not in MODES:raise ValueError('Only the two set objectives')
    settings=dict(cfg['tracking_mpc'],**cfg['framing_mpc']);settings.update(visibility_target='box',following_objective='region')
    settings['weights']=dict(settings['weights'],image_area=float(mode=='region_area'))
    return RelativeVelocityScheduleMPCController(cfg['horizon'],cfg['dt'],cfg['constraint_tolerance'],relative_velocity_regularizer=True,input_block_steps=block,**settings)


def verify(p):
    for f,h in {**p['source_sha256'],**p['frozen_previous_sha256']}.items():assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest()==h,f


def prepare(out):
    prior=ROOT/'results/set-objective-20261209';old=json.loads((prior/'protocol.json').read_text());audit=json.loads((prior/'audit.json').read_text());assert audit['completed']==6 and audit['passed_data_integrity']
    sources=dict(old['source_sha256'])
    for f in ['src/drone_following/relative_velocity_schedule_mpc.py','scripts/run_set_delay.py']:
        sources[f]=hashlib.sha256((ROOT/f).read_bytes()).hexdigest()
    frozen=dict(old['frozen_previous_sha256'])
    for f in [prior/name for name in ['protocol.json','audit.json','validation.json']]+[prior/r['path']/name for r in old['rows'] for name in ['summary.json','decisions.json','communication.json','trajectory.npz']]:frozen[str(f.relative_to(ROOT))]=hashlib.sha256(f.read_bytes()).hexdigest()
    rows=[dict(r,delay_steps=2,input_block_steps=2,arm='B') for r in old['rows'] if r['mode'] in MODES]
    p=dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),conditions=4,rows=rows,source_sha256=sources,frozen_previous_sha256=frozen,context_archive=str(prior.relative_to(ROOT)),
        freeze='Only region vs region_area varies within each200ms route pair. Same13state predictor,causal CTRV,relative-velocity regularizer,physical plant/camera/parameters,weights/scales,bounds,N20,dt.1,18s and initial conditions as frozen0ms core. No retuning,otherdelay,newroute,fixed/oracle/noise addition.',
        effective_forecast_settings=dict(mode='shared_ctrv',publish_every_steps=1,delay_steps=0,drop_probability=0,message_age_at_submission_s=0,computation_delay_steps=2,computation_delay_s=.2,update_period_s=.2,input_block_steps=2,forecast_horizon_steps=22,causal_bootstrap_rate_rad_s=0),
        cfg_override='Original communication fields retained for provenance; explicit injected causal_channel uses immediate pub1/drop0/delay0. Source history equals received history only under these ideal conditions.',
        timing='Physics evolves at2ms under committed old input while pending. Initial hover[0,.2). Submit0,2,...176;apply2,4,...178 (89 updates). Poll every100ms but freeze23 submitted forecast states; slice[2:23] supplies21 states atapplication. No pending future message/feedback read, no tail extra solve.',
        velocity='e_v=v_d-vhat_c-omegahat_c*J(p_d-p_c_center), all atapplication-relative stage timestamps includingterminal. Velocity/rate from frozen cropped forecast; samepacket wrapped headings recover constantCTRV rate. Initial packet bootstrap0, nofuturetrue curvature.',
        schedule='Cooperative super builds Tracking once,Schedule addsfourchannel equalities perq2block,RelativeVelocity substitutes onlyobjective refv. Blocks[0,2),...,[18,20). Shared physical bounds and100ms stagecosts; feasible input sequence subset is reduced.',
        warm='Physical application origins2stagesapart: externalallarrays1+core1,terminalrepeat,no projection. True held input forslew,finallyrestore memory evenfailure. Coldretry doesnot shiftagain.',
        waiting='20ms held-input prediction/constraint diagnostics only; actual2ms bounds through bootstrap,pending andafterapply separately. Waiting constraints not added toNLP. Bodyomega/persistent yawref propagate.',
        evaluation='Primarywithin200ms region vs region_area. Full/startup0<=t<4/continuation4<=t<=18;commonprefix ifpartial. Completion,FOV,center/commonarea,preferred-distance/outerexcursions,selectedrelativepaths,commandchanges,2msbounds,runtime. No fixedpointRMSE ranking;acceptedobjectivecomponents separatelyrecomputed.',
        context='0ms six-run archive is context only: latency,updateperiod,andinputblocking change together. No purelatency causal attribution. Runtime offline;nohardware/safety/recursivefeasibility/realtime claim.',
        scope='Four newly authorized bounded combination records after six core conditions. Preserve allfailures/negativeoutcomes; no automatic furtherexperiment ordefaultchange.')
    verify(p);out.mkdir(parents=True,exist_ok=False)
    for f in sources:
        dest=out/'source_snapshot'/f;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/f,dest)
    (out/'protocol.json').write_text(json.dumps(p,indent=2)+'\n')


def execute(out,route,mode):
    p=json.loads((out/'protocol.json').read_text());verify(p);r=next(r for r in p['rows'] if r['route']==route and r['mode']==mode);cfg=r['config'];directory=out/r['path'];directory.mkdir(parents=True,exist_ok=False)
    controller=controller_for(cfg,mode)
    m,events,a,comm=simulate(cfg,'current_state_cv',DELAY,controller,'B',forecast_channel=causal_channel(cfg['horizon']+DELAY,cfg['dt']))
    a['selected_bearing_rad']=np.arctan2(a['framing_relative_position'][:,1],-a['framing_relative_position'][:,0])
    m.update(controller='framing_'+mode,information_mode='causal_ctrv',set_objective_windows=windows(a,cfg),relative_velocity_regularizer=True,input_block_steps=DELAY,input_blocks=controller.input_blocks,
        timing_scope='200ms prescribed computationwait/updateperiod,Bapplicationalignment andphysicalwarmshift,q2futureinputblocking. Trueplant holdsoldinput whilepending. Walltime isnotprescribeddelay orrealtime proof.')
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
