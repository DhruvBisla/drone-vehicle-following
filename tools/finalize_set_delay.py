"""Verify frozen artifacts and record separate numerical/analysis provenance."""
import hashlib,json,re,shutil,sys
from pathlib import Path
from datetime import datetime,timezone
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'))
from run_set_delay import verify,ROUTES,MODES
root=ROOT/'results/set-delay-20261209';p=json.loads((root/'protocol.json').read_text());verify(p)
audit=json.loads((root/'audit.json').read_text());comparison=json.loads((root/'comparison.json').read_text())
assert audit['passed_data_integrity'] and audit['completed']==4 and not audit['errors']
log=(root/'tests.log').read_text();match=re.search(r'(\d+) passed in ([\d.]+)s',log);assert match and int(match[1])==367
consistency={}
for route in ROUTES:
 records=[]
 for s in [s for s in p['rows'] if s['route']==route]:
  a=dict(np.load(root/s['path']/'trajectory.npz'));m=json.loads((root/s['path']/'summary.json').read_text())['results'][0];comm=json.loads((root/s['path']/'communication.json').read_text());records.append((a,m,comm,s))
 first=records[0];output={}
 for a,m,comm,s in records:
  for key in ['drone','quaternion_wxyz','euler_rpy_rad','angular_velocity_body_rad_s','yaw_reference_rad']:np.testing.assert_array_equal(a[key][0],first[0][key][0])
  for key in ['car','car_predictions','future_car_truth']:np.testing.assert_array_equal(a[key],first[0][key])
  assert comm==first[2] and m['framing_reference_area']==first[1]['framing_reference_area']
  r=a['framing_relative_position'];b=s['config']['framing_mpc']['following_region'];d=np.linalg.norm(r-np.clip(r,b['preferred_min'],b['preferred_max']),axis=1);idx=np.flatnonzero(d>1e-5);groups=np.split(idx,np.flatnonzero(np.diff(idx)>1)+1) if len(idx) else []
  output[s['mode']]=dict(outside_sample_groups=[dict(first_s=float(g[0]*.1),last_s=float(g[-1]*.1),samples=int(len(g))) for g in groups],outside_samples=len(idx),state_samples=len(r),maximum_distance_m=float(d.max()),target=m['framing_reference_area'])
 consistency[route]=dict(initial_arrays_bitwise_equal=True,all_car_forecasts_bitwise_equal=True,communications_identical=True,common_area_reference_identical=True,preferred_excursions=output)
(root/'matched-consistency.json').write_text(json.dumps(consistency,indent=2)+'\n')
analysis_files=['tools/audit_set_delay.py','tools/finalize_set_delay.py','scripts/summarize_set_delay.py','tests/test_set_delay.py','docs/set-delay-study.md','scripts/summarize_set_objective.py','tools/audit_set_objective.py','tools/set_objective_cost.py','tools/audit_forecast_delay.py','tools/audit_forecast_transfer.py','tools/audit_schedule_blocking.py','tools/audit_application_alignment.py','tools/audit_actual_margins.py','tools/audit_framing_results.py','tools/audit_tracking_results.py']
hashfile=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
analysis={}
for f in analysis_files:
 analysis[f]=hashfile(ROOT/f);dest=root/'analysis_snapshot'/f;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/f,dest)
manifest=dict(source_sha256=analysis,numerical_source_unchanged_since_protocol=True,protocol_sha256=hashfile(root/'protocol.json'),scope='Analysis code is separate from frozen numerical source_snapshot. Numerical paths and all prior evidence rechecked against protocol.')
(root/'analysis-manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
outputs=['course-handoff.md','README.md','protocol.json','audit.json','comparison.json','comparison.md','matched-consistency.json','viewpoints.png','viewpoints.pdf','framing.png','framing.pdf','tests.log','preflight.log','analysis-manifest.json']
for s in p['rows']:
 outputs += [s['path']+'/'+name for name in ['summary.json','trajectory.npz','communication.json','decisions.json','case-audit.json','physics-audit.npz','waiting-errors.npz']]
missing=[]
for f in [root/'README.md',root/'comparison.md']:
 for target in re.findall(r'\]\(([^)]+)\)',f.read_text()):
  if target.startswith(('https:','http:','#')):continue
  path=(f.parent/target).resolve()
  if path.name=='validation.json':continue
  if not path.exists():missing.append(str(path))
assert not missing,missing
marginkeys=['actual_altitude_margin_m','actual_speed_margin_mps','actual_roll_pitch_margin_deg','actual_center_depth_margin_m']
physical=sum(r['actual_margins']['physics_steps'] for r in audit['rows'])
for r in audit['rows']:
 for key in marginkeys:assert r['actual_margins'][key]['violating_samples']==0
 assert r['actual_margins']['contact_samples']==0
for r in audit['rows']:
 for phase,margins in r['waiting_and_hold']['actual_2ms_phase_margins'].items():
  for name,values in margins.items():assert values['violating_samples']==0,(r['spec']['path'],phase,name)
 assert r['blocks']['maximum_accepted_input_equality_residual']<=r['spec']['config']['constraint_tolerance']
v=dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),planned=4,recorded=4,completed=4,tests_passed=int(match[1]),test_duration_s=float(match[2]),independent_audit_checks=audit['checks'],physical_intervals=audit['physical_intervals'],physics_steps=physical,passed_data_integrity=True,
 accepted_plans=sum(r['blocks']['accepted_plans'] for r in audit['rows']),maximum_block_residual=max(r['blocks']['maximum_accepted_input_equality_residual'] for r in audit['rows']),all_actual_phase_margins_positive=True,
 actual_minimum_margins={k:min(r['actual_margins'][k]['minimum'] for r in audit['rows']) for k in marginkeys},actual_hard_state_violations=0,contacts=0,
 maximum_independent_objective_discrepancy=max(r['objective_audit']['max_objective_discrepancy'] for r in audit['rows']),matched_consistency=consistency,
 protocol_source_hashes_verified=True,prior_archive_hashes_verified=True,source_files=len(p['source_sha256']),prior_frozen_files=len(p['frozen_previous_sha256']),
 figures_visual_checked=['viewpoints.png','framing.png'],visual_check_scope='Both PNG figures manually viewed; final viewpoint inset placement viewed. Same full trajectories and common axes. Obsidian UI not checked.',
 effective_forecast_settings=p['effective_forecast_settings'],source_plan=dict(path='/Users/yyc/Downloads/set-based-camera-aware-drone-nmpc-basic-plan.pdf',sha256=hashfile(Path('/Users/yyc/Downloads/set-based-camera-aware-drone-nmpc-basic-plan.pdf'))),

 artifact_sha256={f:hashfile(root/f) for f in outputs},limitations=['Preferred and outer geometry are soft.','100ms camera/region evaluation;2ms actual state bounds with interpolated car center;not continuous safety.','Shared illustrative physics;not hardware validation.','Concurrent offline solver walltime;not real-time.','Weave area/center regression retained;no universal best objective.','Prescribed200ms delay with200ms update andq2blocking;not isolated latency.'])
(root/'validation.json').write_text(json.dumps(v,indent=2,allow_nan=False)+'\n');verify(p)
print(json.dumps({k:v[k] for k in ['completed','tests_passed','independent_audit_checks','physics_steps','actual_minimum_margins']}))
