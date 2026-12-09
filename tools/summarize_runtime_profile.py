"""Summarize measured serial NLP timings without assigning unobserved solver work."""
import hashlib,json,os,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from profile_set_runtime import verify
root=ROOT/'results/runtime-profile-20261209';p=json.loads((root/'protocol.json').read_text());verify(p);data=json.loads((root/'results.json').read_text());warm=[r for r in data['records'] if r['kind']=='warm_frozen'];assert len(warm)==24 and len(data['records'])==28
stats=lambda a:dict(median=float(np.median(a)),p95=float(np.percentile(a,95)),maximum=float(np.max(a)),minimum=float(np.min(a)))
rows=[]
for case in p['case_order']:
 for step in [40,140]:
  records=[r for r in warm if r['case']==case and r['submission_step']==step];assert len(records)==3
  entries=[dict(np.load(root/f"trial-{r['order']:02d}/entered-0.npz")) for r in records]
  for other in entries[1:]:
   for key in entries[0]:np.testing.assert_array_equal(entries[0][key],other[key])
  rows.append(dict(case=case,submission_step=step,iterations=[r['raw_stats']['iter_count'] for r in records],pipeline_adjusted_ms=stats([r['timing']['pipeline_excluding_entry_capture_ms'] for r in records]),pipeline_raw_ms=stats([r['timing']['pipeline_instrumented_ms'] for r in records]),opti_solve_ms=stats([r['timing']['opti_solve_ms'] for r in records]),hessian_ms=stats([1000*r['raw_stats']['t_wall_nlp_hess_l'] for r in records]),jacobian_ms=stats([1000*r['raw_stats']['t_wall_nlp_jac_g'] for r in records]),archived_concurrent_solve_ms=records[0]['comparison']['archived_concurrent_solve_ms']))
for r in data['records']:
 assert r['opti_solve_calls']==1 and r['comparison']['accepted'] and r['comparison']['constraint_residual']<=1e-4
 for key in ['action_max_difference','X_max_difference','U_max_difference','common_slack_max_difference','preferred_slack_max_difference','outer_slack_max_difference','objective_difference']:assert r['comparison'][key]==0
 assert r['reconstruction']['all_used_parameters_covered'] and r['reconstruction']['dual_initial_zero']
keys=['pipeline_instrumented_ms','pipeline_excluding_entry_capture_ms','controller_excluding_entry_capture_ms','opti_solve_ms','entry_capture_ms','solution_value_ms','validation_ms','channel_current_ms','feedback_assembly_ms','waiting_and_crop_ms','warm_alignment_ms','parameter_set_ms','guess_set_ms']
metrics={k:stats([r['timing'][k] for r in warm]) for k in keys}
callbacks={k:stats([1000*r['raw_stats'].get('t_wall_'+k,0.) for r in warm]) for k in ['nlp_f','nlp_g','nlp_grad_f','nlp_jac_g','nlp_hess_l']}
shares={k:stats([1000*r['raw_stats']['t_wall_'+k]/r['timing']['opti_solve_ms'] for r in warm]) for k in ['nlp_jac_g','nlp_hess_l']}
misses={k:dict(over100ms=sum(r['timing'][k]>100 for r in warm),over200ms=sum(r['timing'][k]>200 for r in warm),samples=len(warm)) for k in ['pipeline_instrumented_ms','pipeline_excluding_entry_capture_ms','opti_solve_ms']}
summary=dict(warm_requests=24,distinct_warm_problems=8,startup_requests=4,rows=rows,timing=metrics,callback_wall_ms=callbacks,callback_fraction_of_opti_solve=shares,threshold_counts=misses,all_archived_solutions_exact=True,all_repeated_inputs_bitwise_equal=True,linear_factorization_timing_available=False,constructors=data['constructors'],startup=[r for r in data['records'] if r['kind']=='first_use'],limits='Selectedt4/t14 problems,3repeats each. Percentiles descriptive,not long-run tail estimate. Single process not system idle. Instrumentation capture subtracted explicitly,remaining timer overhead retained. No solver-time residual assigned to factorization.')
(root/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
lines=['# Serial MPC runtime profile','',
 'The dominant measured warm-solve work is exact derivative evaluation. Across24 warm requests, the median measured Hessian callback fraction is62.28% of opti.solve and Jacobian fraction20.25%. Validation takes about0.032ms and is not the main cause. The slower weave t14 problems also need24/28 iterations, versus14/15 elsewhere. Factorization time was not separately exposed and is not inferred from the remaining solver time.','',
 'All28 requests succeed with exactly the archived X,U,optimized slacks,actions and objective values. Full used parameters and actual initial guesses are checked at solver entry, including two-stage warm shifting and real held slew input. Repeated problems have bitwise-identical x0,p and zero dual initials; no repeated result seeds the next repetition. No control was executed.','',
 '| Frozen case | Submit time [s] | Iterations | Pipeline median [ms] | opti.solve median [ms] | Hessian callbacks [ms] | Jacobian callbacks [ms] |',
 '|---|---:|---|---:|---:|---:|---:|']
for r in rows:lines.append(f"| {r['case']} | {r['submission_step']*.1:.1f} | {','.join(map(str,r['iterations']))} | {r['pipeline_adjusted_ms']['median']:.3f} | {r['opti_solve_ms']['median']:.3f} | {r['hessian_ms']['median']:.3f} | {r['jacobian_ms']['median']:.3f} |")
lines+=['','Pipeline here excludes measured solve-entry capture overhead but retains other instrumentation overhead. It covers current channel update,feedback assembly,held-input prediction,cropping,warm alignment,controller setup/solve/acceptance and held-memory restoration. It excludes file I/O,channel-history reconstruction,event/log serialization,debug hold-vs-plan checks,plotting and hardware transport. It is a defined software-pipeline benchmark, not sensor-to-actuator latency.','',
 '| Measurement, warm24 | Median [ms] | p95 [ms] | Max [ms] |',
 '|---|---:|---:|---:|']
for k in keys:
 r=metrics[k];lines.append(f"| {k} | {r['median']:.4f} | {r['p95']:.4f} | {r['maximum']:.4f} |")
lines+=['','The raw instrumented pipeline exceeds200ms for23/24 calls; after subtracting the separately measured entry capture,21/24 remain above200ms. Every warm call exceeds100ms. The adjusted median is217.47ms,p95380.63ms,max386.64ms. These selected8 problems with3 repeats do not estimate deployment tail probabilities. The capture overhead median is3.53ms; all other wrapper/timer overhead is retained. The empty clock-pair calibration is recorded in results.json and does not include all Python wrapper/list overhead.','',
 '## First use and construction','',
 '| Case | Controller constructor [ms] | Waiting-step constructor [ms] | First pipeline excluding capture [ms] | First opti.solve [ms] |',
 '|---|---:|---:|---:|---:|']
for c in data['constructors']:
 r=next(r for r in data['records'] if r['case']==c['case'] and r['kind']=='first_use');lines.append(f"| {c['case']} | {c['controller_constructor_ms']:.2f} | {c['waiting_step_constructor_ms']:.2f} | {r['timing']['pipeline_excluding_entry_capture_ms']:.2f} | {r['timing']['opti_solve_ms']:.2f} |")
lines+=['','Each case uses a fresh controller instance. They share one Python process, so process-global library initialization may differ for the first case. Startup includes first-use solver work and cold solution; those internal shares are not isolated. Large startup is separate from the sustained warm cost. No cold retry occurred.','',
 '## What optimization does this evidence support?','',
 'The first candidate to review is C-code JIT execution of the same exact CasADi objective/constraint derivative callbacks, with no fast-math or FP contraction. Keep the13-state dynamics,5RK4substeps,N20,all bounds/weights,IPOPT algorithm,exact Hessian and acceptance tolerance. Compile/setup cost must be separately reported. Numerical differences from compiled floating-point evaluation and nonconvex solver paths remain possible and must be checked. This candidate is proposed, not implemented in this profile.','',
 'Direct input-block parameterization remains a later mathematically equivalent candidate. Current q2 uses653 scalar variables/1893 constraint rows and retains80 scalar U variables plus40 block equalities. Replacing them with40 independent block controls would remove40 variables/40 equalities, but the dominant measured work is exact callback evaluation, not proven linear-system cost. No speedup is assumed for either candidate.','',
 'Original records used two concurrent route workers. Serial results show sustained costs remain, so concurrency alone does not explain the median. Same-model fixed comparators had lower warm cost, so model complexity alone is not an established cause either. The13-state predictor is retained.','',
 '## Reproduction and provenance','',
 'Frozen protocol: protocol.json. Raw entry vectors and complete stats: trial-*/entered-0.npz and record.json. Raw/adjusted timings,constructors and load: results.json and environment-before/after.json. One profiler process; aggregate load recorded,other desktop work uncontrolled. No thread environment changes. Existing numerical sources and archives are hash-verified before and after.','',
 'Run the frozen harness with a new output directory; do not overwrite this28-request archive:','',
 '```sh','.venv/bin/python tools/profile_set_runtime.py --output results/runtime-profile-reproduction --prepare','.venv/bin/python tools/profile_set_runtime.py --output results/runtime-profile-reproduction','```']
(root/'README.md').write_text('\n'.join(lines)+'\n')
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'.cache/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,ax=plt.subplots(figsize=(11,5),layout='constrained');x=np.arange(len(rows));width=.24
for offset,key,label,color in [(-width,'opti_solve_ms','opti.solve','#555a60'),(0,'hessian_ms','Exact Hessian callbacks','#b45c3b'),(width,'jacobian_ms','Constraint Jacobian callbacks','#2678a4')]:ax.bar(x+offset,[r[key]['median'] for r in rows],width,label=label,color=color)
ax.axhline(200,color='black',ls=':',lw=1,label='200 ms reference');ax.set_xticks(x,[r['case'].replace('smooth_lane_change','Lane').replace('speed_weave','Weave').replace('region_area','R+A').replace('region','R')+'\nt='+str(r['submission_step']/10) for r in rows]);ax.set(ylabel='Median wall time [ms], 3 repeats',title='Measured exact derivative callbacks dominate these frozen warm solves');ax.legend(fontsize=9);ax.grid(axis='y',alpha=.2)
for ext in ['png','pdf']:fig.savefig(root/f'profile.{ext}',dpi=170)
plt.close(fig)
sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
manifest=dict(numerical_source_hashes_verified=True,input_hashes_verified=True,repeated_entry_vectors_identical=True,all28_solutions_match_archive=True,analysis_source_sha256={'tools/summarize_runtime_profile.py':sha(Path(__file__))},artifact_sha256={str(f.relative_to(root)):sha(f) for f in root.rglob('*') if f.is_file() and f.name not in ['validation.json']},scope='No extra solve;read-only validation/summary of28requests. Figure visual review tracked in final handoff.')
(root/'validation.json').write_text(json.dumps(manifest,indent=2)+'\n');verify(p);print('Validated28serial requests and generated report')
