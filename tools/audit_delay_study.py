"""Audit prescribed latency, causal feedback, held inputs and fresh physical replay."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
import run_tracking_experiment as runner
import audit_framing_results as framing
from audit_actual_margins import replay_margins
from drone_following.scenarios import car_trajectory
from drone_following.state import CarState


def check_timing(arrays, events, communication, cfg, delay, mode, check):
    steps = len(arrays['inputs']); num = round(cfg['duration_s']/cfg['dt']); dt=cfg['dt']
    accepted = [e for e in events if e['solver']['accepted']]
    failed = [e for e in events if not e['solver']['accepted']]
    check.require(len(failed) <= 1 and (not failed or events[-1] is failed[0]), 'Only final decision may be rejected')
    check.require(len(arrays['drone']) == steps+1, 'State/physical-interval coverage')
    expected_starts = list(range(0, max(0, num-delay), max(1, delay)))
    if failed:
        check.require(failed[0]['ready_step'] == steps and steps < num, 'Stop when rejected result becomes available')
        expected_starts = [k for k in expected_starts if k <= failed[0]['step']]
    else:
        check.require(steps == num, 'No rejection requires full physical duration')
    check.require([e['step'] for e in events] == expected_starts, 'Single-job submission schedule')
    check.require(len(communication) == steps+bool(failed), 'Communication polled at every active sample')
    truth = car_trajectory(num+cfg['horizon']+1, dt, cfg['scenario'])
    check.close(arrays['car'], truth[:steps+1], 'Unchanged car route')
    channel = runner.information_prediction(mode, cfg['horizon'], dt, cfg['communication'])
    source_predictions=[]
    for k, logged in enumerate(communication):
        row=truth[k];pred, diag=channel.predict(k,CarState(k*dt,row[:3],row[3:6],row[6]))
        check.require(diag == logged, f'Causal packet history at{k}')
        source_predictions.append(np.array([runner.state_vector(s) for s in pred]))
    check.close(arrays['solve_steps'], [e['step'] for e in accepted], 'Accepted solve indices')
    check.close(arrays['apply_steps'], [e['step']+delay for e in accepted], 'Accepted application indices')
    for i, e in enumerate(events):
        start=e['step'];check.require(e['decision_index']==i and e['ready_step']==start+delay, f'Job timing{i}')
        check.close(e['feedback_state'], arrays['drone'][start], f'Current drone feedback{i}')
        check.close(e['feedback_attitude_rpy'], arrays['euler_rpy_rad'][start], f'Current attitude feedback{i}')
        check.close(e['feedback_body_omega'], arrays['angular_velocity_body_rad_s'][start], f'Current body rate{i}')
        check.close(e['feedback_yaw_reference'], arrays['yaw_reference_rad'][start], f'Current controller memory{i}')
        check.require(e['communication']==communication[start], f'Frozen message at solve{i}')
        if e['solver']['accepted']:
            check.require(e['applied_step']==start+delay, f'No early command application{i}')
        else:
            check.require(e['applied_step'] is None and e['action'] is None, 'Rejected command never applied')
    for i, e in enumerate(accepted):
        check.close(arrays['car_predictions'][i],source_predictions[e['step']],f'No future vehicle information{i}')
        check.close(arrays['control_predictions'][i,:,0],e['action'],f'First planned command{i}')
        check.close(arrays['control_predictions'][i], e['solver']['prediction_inputs'], f'Full planned commands{i}')
        initial=np.r_[e['feedback_state'],np.array(e['feedback_attitude_rpy'])[:2],e['feedback_body_omega'],e['feedback_yaw_reference']]
        check.close(arrays['drone_predictions'][i,:,0],initial,f'Prediction initialized at solve time{i}',atol=cfg['constraint_tolerance'])
    for k in range(steps):
        available=[e for e in accepted if e['step']+delay <= k]
        event=available[-1] if available else None
        expected=np.zeros(4) if event is None else np.array(event['action'])
        check.close(arrays['inputs'][k],expected,f'Held applied control{k}')
        check.require(arrays['command_origin_decision'][k]==(-1 if event is None else event['decision_index']),f'Applied command provenance{k}')
        if event is None:
            check.require(np.isnan(arrays['active_drone_state_age_s'][k]) and np.isnan(arrays['active_car_message_age_s'][k]), 'Initial hover has no observation age')
        else:
            age=(k-event['step'])*dt
            check.close(arrays['active_drone_state_age_s'][k],age,f'Drone observation age{k}')
            check.close(arrays['active_car_message_age_s'][k],event['communication']['age_s']+age,f'Vehicle source age{k}')
    return accepted


def audit_case(directory, cfg, mode, delay):
    with np.load(directory/'trajectory.npz') as f: arrays=dict(f)
    events=json.loads((directory/'decisions.json').read_text()); communication=json.loads((directory/'communication.json').read_text())
    manifest=json.loads((directory/'summary.json').read_text());result=manifest['results'][0]
    check=framing.base.Check();check.require(manifest['config']==cfg,'Frozen configuration')
    framing.base.source_audit(manifest,check)
    accepted=check_timing(arrays,events,communication,cfg,delay,mode,check)
    check.require(result['executed_steps']==len(arrays['inputs']) and result['completed']==(len(arrays['inputs'])==round(cfg['duration_s']/cfg['dt'])),'Completion reported faithfully')
    check.require(result['accepted_solves']==len(accepted) and result['applied_updates']==len(accepted),'Decision/update counts')
    check.require(result['failed_solves']==len(events)-len(accepted),'Rejected decision count')
    check.require(result['prescribed_delay_steps']==delay,'Reported prescribed delay')
    check.close(result['prescribed_delay_s'],delay*cfg['dt'],'Reported delay seconds')
    for series,field in [('active_drone_state_age_s','active_drone_state_age_max_s'),
                         ('active_car_message_age_s','active_car_message_age_max_s')]:
        finite=arrays[series][np.isfinite(arrays[series])]
        if len(finite):check.close(result[field],finite.max(),field)
        else:check.require(result[field] is None,field+' absent before first update')
    for e in accepted:
        check.require(e['solver']['return_status'] in ['Solve_Succeeded','Solved_To_Acceptable_Level'],'Accepted solver status')
        check.require(e['solver']['max_constraint_residual']<=cfg['constraint_tolerance'],'Accepted solver residual')
    for key, value in framing.base.recompute_metrics(arrays,cfg).items():
        if value is None: check.require(result[key] is None,f'{key} None')
        else: check.close(result[key],value,f'Recomputed {key}')
    geometry=framing.compare_framing('framing_region',result,arrays,cfg,check)
    starts=arrays['solve_steps'];decision_arrays=dict(arrays)
    decision_arrays['inputs']=arrays['control_predictions'][:,:,0]
    decision_arrays['euler_rpy_rad']=arrays['euler_rpy_rad'][starts]
    constraints=framing.check_predicted_constraints('framing_region--mujoco_rigid_body--'+mode,decision_arrays,accepted,cfg,check)
    recurrence=framing.check_same_model_dynamics('decisions',decision_arrays,cfg,check)
    controls=arrays['control_predictions'];tol=cfg['constraint_tolerance']
    states=arrays['drone_predictions'][:,:,1:]
    check.require(np.all(states[:,2]>=2-tol),'All future altitude bounds')
    check.require(np.all(np.sum(states[:,3:6]**2,axis=1)<=cfg['tracking_mpc']['max_speed_mps']**2+tol),'All future speed bounds')
    check.require(np.all(np.abs(states[:,7:9])<=np.deg2rad(cfg['tracking_mpc']['max_tilt_deg'])+tol),'All future roll/pitch bounds')
    check.require(np.all(np.abs(controls[:,:3])<=6+tol) and np.all(np.abs(controls[:,3])<=2+tol),'All future command limits')
    force=controls[:,:3]+np.array([0,0,9.81])[None,:,None]
    check.require(np.all(np.sum(force**2,axis=1)<=625+tol),'Future thrust norm')
    check.require(np.all(np.sum(force[:,:2]**2,axis=1)<=(force[:,2]*np.tan(np.deg2rad(35)))**2+tol),'Future force cone')
    reintegration=framing.base.reintegrate(result,arrays,cfg,check)
    margins=replay_margins(arrays,cfg,check,directory/'physics-audit.npz')
    regression=None
    if delay==0:
        old=ROOT/'results/smooth-saturation-20261208/team_route'/f'framing_region--mujoco_rigid_body--{mode}.npz'
        with np.load(old) as archive:
            regression={k:bool(np.array_equal(arrays[k],archive[k],equal_nan=True)) for k in archive.files}
        check.require(all(regression.values()),'Zero-delay full arrays match original matrix bitwise')
    return dict(directory=str(directory),metrics=result,passed_data_integrity=not check.errors,
                checks=check.count,errors=check.errors,geometry=geometry,predicted_constraints=constraints,
                same_model_recurrence=recurrence,reintegration=reintegration,actual_margins=margins,
                rejected_decisions=[dict(start_step=e['step'],ready_step=e['ready_step'],
                                         solver=e['solver']) for e in events if not e['solver']['accepted']],
                zero_delay_bitwise_regression=regression)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('archive',type=Path);args=p.parse_args();root=args.archive
    protocol=json.loads((root/'protocol.json').read_text());rows=[]
    for f,h in protocol['source_sha256'].items():assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest()==h,f
    for mode in protocol['modes']:
        for delay in protocol['delay_steps']:
            cfg=dict(protocol['config']);cfg['information_modes']=[mode]
            directory=root/f'{mode}/delay-{delay}'
            manifest=json.loads((directory/'summary.json').read_text())
            assert manifest['protocol_sha256']==hashlib.sha256((root/'protocol.json').read_bytes()).hexdigest()
            rows.append(audit_case(directory,cfg,mode,delay));print(f'Audited {mode}/delay-{delay}',flush=True)
    errors=[e for row in rows for e in row['errors']]
    report=dict(planned=8,recorded=len(rows),completed=sum(r['metrics']['completed'] for r in rows),
                audit_checks=sum(r['checks'] for r in rows),passed_data_integrity=not errors,errors=errors,
                physical_control_intervals=sum(r['metrics']['executed_steps'] for r in rows),rows=rows,
                scope='Prescribed latency with continued hard-clipped MuJoCo physics and held commands; same-model constraints, independent projection and fresh replay. Actual state violations are reported, not hidden by data-integrity status.')
    (root/'audit.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:report[k] for k in ['planned','completed','audit_checks','passed_data_integrity']}))
    if errors:raise SystemExit(1)


if __name__=='__main__':main()
