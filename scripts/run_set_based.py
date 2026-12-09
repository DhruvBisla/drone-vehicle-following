"""Archive-independent entry to the completed 13-state set formulations.
This packages existing controller/configuration/execution code, without changing
its mathematics or defaults. The optional compiled backend is not enabled here.
"""
import argparse,hashlib,json,sys,time,uuid
from pathlib import Path
import numpy as np
import run_tracking_experiment as base
from forecast_execution import simulate
from run_pattern_study import case_config
from run_turning_diagnosis import causal_channel
from run_set_objective_study import controller_for as plain_controller,windows,ROUTES
from run_set_delay import controller_for as scheduled_controller
from drone_following.following_patterns import ShotSchedule
ROOT=Path(__file__).resolve().parents[1]
CONFIG=ROOT/'configs/set_based_tracking.json'


def configured_case(route,objective,delay_ms,duration_s=None):
    if route not in ROUTES or objective not in ('region','region_area') or delay_ms not in (0,200):raise ValueError('Unsupported route/objective/delay')
    cfg=case_config(json.loads(CONFIG.read_text()),route,ShotSchedule())
    comm=cfg['communication']
    if (comm['publish_every_steps'],comm['delay_steps'],comm['drop_probability']) != (1,0,0.):raise ValueError('This entry requires the configured ideal current-state channel')
    for key in ['d_ref','d_min','cam_tilt_deg','fov_h_deg','fov_v_deg','fov_margin']:
        if cfg['mpc'][key]!=cfg['tracking_mpc'][key]:raise ValueError('Controller/evaluation geometry mismatch: '+key)
    if duration_s is not None:
        if not np.isfinite(duration_s) or duration_s<.3 or abs(duration_s/cfg['dt']-round(duration_s/cfg['dt']))>1e-8:raise ValueError('Duration must be a finite multiple of0.1s,at least0.3s')
        cfg['duration_s']=float(duration_s)
    delay=delay_ms//100
    cfg['controllers']=['framing_'+objective];cfg['information_modes']=['causal_ctrv'];cfg['communication']['prediction_steps']=cfg['horizon']+delay
    effective=dict(information_mode='causal_ctrv',publish_every_steps=1,communication_delay_steps=0,drop_probability=0.,bootstrap_yaw_rate_rad_s=0.,prescribed_compute_delay_s=delay_ms/1000,control_update_period_s=max(1,delay)*cfg['dt'],input_block_steps=max(1,delay))
    return cfg,delay,effective


def source_manifest():
    paths={Path(__file__).resolve(),CONFIG,ROOT/'pyproject.toml',ROOT/'uv.lock'}
    paths.update((ROOT/'src/drone_following').glob('*.py'))
    paths.update((ROOT/'models').glob('*.xml'))
    for module in list(sys.modules.values()):
        file=getattr(module,'__file__',None)
        if file:
            path=Path(file).resolve()
            if getattr(module,'__name__','').startswith('drone_following') and ROOT/'src' not in path.parents:raise RuntimeError('Project package imported from another checkout;set PYTHONPATH to this checkout/src')
            if path.suffix=='.py' and (ROOT/'src' in path.parents or ROOT/'scripts' in path.parents):paths.add(path)
    return {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}


def run(out,route,objective,delay_ms,duration_s=None,prepare_only=False):
    cfg,delay,effective=configured_case(route,objective,delay_ms,duration_s)
    out=Path(out) if out is not None else ROOT/'outputs'/'set-based'/uuid.uuid4().hex[:12]
    if not out.is_absolute():out=ROOT/out
    out=out.resolve()
    for parent in out.parents:
        if parent==ROOT:break
        if (parent/'protocol.json').exists():raise ValueError('Output must not be nested inside an existing experiment')
    out.mkdir(parents=True,exist_ok=False)
    protocol=dict(entry='archive-independent run_set_based.py',route=route,objective=objective,config=cfg,effective_settings=effective,source_sha256=source_manifest(),runtime_backend='original exact CasADi derivatives;experimental compiled backend is not enabled',initialization='Same nominal rear position/current car velocity,level yaw,bodyomega0,persistent yawref as frozen set studies;not a turning equilibrium.',scope='User-run reproduction,not a new research matrix. Soft preferred/outer conditions;2ms audit needed for denseactualbounds;no hardware/realtime/safety proof.')
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
    if prepare_only:
        print(json.dumps(dict(protocol=str((out/'protocol.json').resolve()),simulation_executed=False)))
        return 0
    start=time.perf_counter_ns();controller=plain_controller(cfg,objective) if delay==0 else scheduled_controller(cfg,objective,block=delay);construction_ms=(time.perf_counter_ns()-start)/1e6
    m,events,a,comm=simulate(cfg,'current_state_cv',delay,controller,'B',forecast_channel=causal_channel(cfg['horizon']+delay,cfg['dt']))
    a['selected_bearing_rad']=np.arctan2(a['framing_relative_position'][:,1],-a['framing_relative_position'][:,0])
    m.update(controller='framing_'+objective,information_mode='causal_ctrv',set_objective_windows=windows(a,cfg),relative_velocity_regularizer=True,controller_construction_ms=construction_ms,effective_settings=effective,timing_scope='Prescribed computationdelay,independent of offline walltime;original solver timing excludes wrapper overhead.')
    if delay:m.update(input_block_steps=delay,input_blocks=controller.input_blocks)
    report=base.manifest(cfg);report.update(results=[m],source_sha256=protocol['source_sha256'],effective_forecast_settings=effective)
    np.savez_compressed(out/'trajectory.npz',**a)
    for name,value in [('summary',report),('decisions',events),('communication',comm)]:(out/f'{name}.json').write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
    for f,h in protocol['source_sha256'].items():assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest()==h,f
    print(json.dumps(dict(output=str(out.resolve()),completed=m['completed'],executed_steps=m['executed_steps'],objective=objective,prescribed_delay_ms=delay_ms)))
    return 0 if m['completed'] else 2


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,help='Fresh directory;relative paths resolve from repo root;default outputs/set-based/<unique-id>');p.add_argument('--route',choices=ROUTES,default=ROUTES[0]);p.add_argument('--objective',choices=['region','region_area'],default='region');p.add_argument('--delay-ms',type=int,choices=[0,200],default=0);p.add_argument('--duration',type=float,help='Default18s;shorter duration only for smoke checks');p.add_argument('--prepare-only',action='store_true');a=p.parse_args()
    raise SystemExit(run(a.output,a.route,a.objective,a.delay_ms,a.duration,a.prepare_only))
