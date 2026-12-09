"""Read-only analysis of frozen shared-MX derivative JIT requests; no optimizer invocation."""
from profile_set_runtime import *
import argparse


def distribution(values):
    a=np.asarray(values,float)
    return dict(n=len(a),median=float(np.median(a)),p95=float(np.percentile(a,95)),maximum=float(np.max(a)))


def main(root):
    protocol=json.loads((root/'protocol.json').read_text());baseline=ROOT/protocol['profile']
    for f,h in {**protocol['source_sha256'],**protocol['frozen_numerical_source_sha256']}.items():assert sha(ROOT/f)==h
    assert sha(baseline/'validation.json')==protocol['profile_manifest_sha256']
    old=json.loads((baseline/'results.json').read_text());new=json.loads((root/'candidate/results.json').read_text());sent=json.loads((root/'sentinel/results.json').read_text());der=json.loads((root/'derivative-preflight.json').read_text())
    assert der['passed'] and der['points']==16 and len(new['records'])==28 and len(sent['records'])==4
    for part in ['candidate','sentinel']:assert json.loads((root/part/'entry-validation.json').read_text())['all_entries_bitwise_equal_to_profile']
    rows=[]
    for case in protocol_case_order(root):
        for step in [40,140]:
            select=lambda data:[r for r in data['records'] if r['case']==case and r['submission_step']==step]
            a=select(old);b=select(new);assert len(a)==len(b)==3
            metric=lambda records,k:distribution([r['timing'][k] for r in records])
            ref=metric(a,'pipeline_excluding_entry_capture_ms');got=metric(b,'pipeline_excluding_entry_capture_ms')
            rows.append(dict(case=case,step=step,reference_pipeline_ms=ref,jit_pipeline_ms=got,speedup_ratio=ref['median']/got['median'],reference_opti_ms=metric(a,'opti_solve_ms'),jit_opti_ms=metric(b,'opti_solve_ms'),reference_iterations=[r['raw_stats']['iter_count'] for r in a],jit_iterations=[r['raw_stats']['iter_count'] for r in b],reference_callbacks_ms={k:distribution([r['raw_stats']['t_wall_'+k]*1000 for r in a]) for k in ['nlp_hess_l','nlp_jac_g']},jit_callbacks_ms={k:distribution([r['raw_stats']['t_wall_'+k]*1000 for r in b]) for k in ['nlp_hess_l','nlp_jac_g']},comparison_max={k:max(abs(r['comparison'][k]) for r in b) for k in ['action_max_difference','X_max_difference','U_max_difference','common_slack_max_difference','preferred_slack_max_difference','outer_slack_max_difference','objective_difference','constraint_residual']}))
    # Independently evaluate original uncompiled full f/g at every candidate.
    audits=[];configs=json.loads((root/'candidate/protocol.json').read_text())['rows']
    for spec in configs:
        c=controller_for(spec['config'],spec['mode']);o=c.opti;pack=ca.Function('pack',[c.X,c.U,c.slack,c.region_slack,c.outer_slack],[o.x]);evaluate=ca.Function('evaluate_original',[o.x,o.p],[o.f,o.g,o.lbg,o.ubg])
        for part,data in [('candidate',new),('sentinel',sent)]:
            for r in data['records']:
                if r['case']!=spec['path']:continue
                d=root/part/f"trial-{r['order']:02d}";e=np.load(d/'entered-0.npz');s=np.load(d/'solution.npz');x=np.asarray(pack(*[s[k] for k in ['X','U','common','preferred','outer']])).ravel();f,g,lb,ub=[np.asarray(v).ravel() for v in evaluate(x,e['p'])];residual=float(np.max(np.maximum(np.maximum(lb-g,g-ub),0)))
                assert np.isfinite(x).all() and np.isfinite(f).all() and np.isfinite(g).all() and residual<=1e-4
                ref=next(t for t in old['records'] if all(t[k]==r[k] for k in ['case','submission_step','repeat']));a=np.load(baseline/f"trial-{ref['order']:02d}"/'solution.npz');delta=s['X']-a['X']
                audits.append(dict(part=part,order=r['order'],case=r['case'],submission_step=r['submission_step'],original_graph_residual=residual,original_graph_objective=float(f[0]),position_prediction_max_m=float(np.max(np.linalg.norm(delta[:3],axis=0))),velocity_prediction_max_m_s=float(np.max(np.linalg.norm(delta[3:6],axis=0))),yaw_roll_pitch_max_rad=float(np.max(np.abs(delta[6:9]))),body_omega_max_rad_s=float(np.max(np.abs(delta[9:12]))),yaw_reference_max_rad=float(np.max(np.abs(delta[12]))),accepted=r['comparison']['accepted'],solve_calls=r['opti_solve_calls']))
    assert len(audits)==32 and all(a['accepted'] and a['solve_calls']==1 for a in audits)
    warm=[r for r in new['records'] if r['kind']=='warm_frozen'];sentinels=[]
    for r in sent['records']:
        row=next(v for v in rows if v['case']==r['case'] and v['step']==140)
        sentinels.append(dict(case=r['case'],reference_pipeline_median_ms=row['reference_pipeline_ms']['median'],sentinel_pipeline_ms=r['timing']['pipeline_excluding_entry_capture_ms'],sentinel_opti_ms=r['timing']['opti_solve_ms'],iterations=r['raw_stats']['iter_count'],comparison=r['comparison'],callback_wall_ms={k:r['raw_stats']['t_wall_'+k]*1000 for k in ['nlp_hess_l','nlp_jac_g']}))
    compiler=[json.loads(l) for l in (root/'compiler-invocations.jsonl').read_text().splitlines()];assert all(c['returncode']==0 for c in compiler)
    for c in compiler:
        assert c['argv'][0]=='/usr/bin/clang'
        if '-c' in c['argv'] or '-shared' in c['argv']:
            for flag in protocol['flags']:assert flag in c['argv']
        assert '-ffast-math' not in c['argv']
    thresholds={k:{str(t):sum(r['timing'][k]>t for r in warm) for t in [100,200]} for k in ['pipeline_instrumented_ms','pipeline_excluding_entry_capture_ms','opti_solve_ms']}
    summary=dict(sentinel_pipeline_is_warm_comparable=False,construction_probe_note='Opti.to_function creates a solver closure but does not prewarm the subsequent original Opti.solve;first optimizer pipeline still includes lazy setup. Warm24 follow a first solve in each actual instance.',rows=rows,warm_requests=24,warm_pipeline_ms=distribution([r['timing']['pipeline_excluding_entry_capture_ms'] for r in warm]),warm_opti_ms=distribution([r['timing']['opti_solve_ms'] for r in warm]),threshold_exceedance_counts=thresholds,sentinels=sentinels,derivative_preflight_passed=True,independent_original_graph_audits=audits,candidate_setup=json.loads((root/'candidate/backend-setup.json').read_text()),sentinel_setup=json.loads((root/'sentinel/backend-setup.json').read_text()),first_use=[r for r in new['records'] if r['kind']=='first_use'],compiler=compiler,limits=protocol['interpretation'])
    dump(root/'summary.json',summary)
    lines=['# Shared-MX exact-derivative frozen-problem benchmark','',f"All 28 JIT requests and four non-JIT sentinels were accepted by the original gate. No control was executed. The 24 warm JIT requests have adjusted software-pipeline median {summary['warm_pipeline_ms']['median']:.3f} ms, p95 {summary['warm_pipeline_ms']['p95']:.3f} ms; {thresholds['pipeline_excluding_entry_capture_ms']['200']}/24 exceed 200 ms. These are eight selected problems repeated three times, not deployment tail probabilities.",'','## Paired frozen problems','','| Case | Submit [s] | Original median [ms] | JIT median [ms] | Ratio | Original / JIT iterations | JIT p95 [ms] |','|---|---:|---:|---:|---:|---|---:|']
    for r in rows:lines.append(f"| {r['case']} | {r['step']/10:g} | {r['reference_pipeline_ms']['median']:.3f} | {r['jit_pipeline_ms']['median']:.3f} | {r['speedup_ratio']:.2f} | {r['reference_iterations']} / {r['jit_iterations']} | {r['jit_pipeline_ms']['p95']:.3f} |")
    lines+=['','Pipeline includes current packet prediction, feedback assembly, committed-input propagation/cropping, physical-time warm shift, controller setup/solve/validation and held-input restoration. Only measured solver-entry capture is subtracted; other instrumentation overhead remains. It excludes backend setup, file/log I/O, channel-history reconstruction, hardware transport and physics simulation. Raw timings remain in candidate/results.json.','', '## Equivalence and solution checks','','Identical symbolic objective/constraints, exact Hessian, 13-state dynamics, integration, horizon, all weights/bounds, IPOPT algorithm/options and acceptance tolerance are retained. Only derivative representation/execution changes: graph generation preserves shared MX calls, while the candidate retains the original expanded f/g and injects compiled exact gradient/Jacobian/Lagrangian-Hessian callbacks. IPOPT reads these as External functions; those actual callbacks are the ones validated. All x0, p and initial dual arrays match the original profile bitwise for every request; each repetition resets archive memory independently.','', 'Uncompiled/compiled f, g, gradient, Jacobian and full Lagrangian Hessian pass the predeclared absolute-plus-relative tolerances at eight x0 and eight archived accepted solutions. Shapes, sparsity and finite values match. Diagnostic multipliers are lambda[j]=0.1 sin(1+j), objective factor=1; they are not archived optimal multipliers. See derivative-preflight.json for all errors.','', 'Every returned solution is independently evaluated against the original uncompiled objective and full constraint graph. Full solution/action/slack/objective differences are retained in summary.json, with physical-state prediction differences. Numerical equivalence at these points does not establish closed-loop equivalence or a safety guarantee.','', '## Construction, compilation and first use','','| Case | Controller constructor [ms] | Configuration-probe construction using library [ms] | First optimizer pipeline [ms] |','|---|---:|---:|---:|']
    for s,r in zip(summary['candidate_setup'],summary['first_use']):lines.append(f"| {r['case']} | {s['constructor_ms']:.3f} | {s['backend_construction_ms']:.3f} | {r['timing']['pipeline_excluding_entry_capture_ms']:.3f} |")
    lines+=['','Opti.to_function constructs an unused solver closure without invoking it. It is a configuration/External-binding probe, not prewarming the subsequent original Opti.solve instance; that first call still includes lazy setup. The probe timing is separate overhead and is not a clean cold-start comparison with the earlier profile. Successful compiler invocations and durations are in compiler-invocations.jsonl (region530.067s,area931.967s). Earlier interrupted attempts,calendar-clock correction,API-binding correction,size-gate exception and user cancellation of time/size caps are separately preserved. The uncapped area log inherits an obsolete600s label; its controlling wrapper and monotonic metadata have no fixed deadline. Only the final successful builds are listed as usable libraries; generated C/library files are retained under build/. All fresh controllers reuse the same prevalidated library for that objective. Library compilation is separate from the table below and is not included in backend or warm timings. There is no compiler cache during the successful builds, but library loading reuses artifacts and OS caches; desktop load is uncontrolled. First use is the first optimizer call after backend construction, a different startup timing decomposition from the earlier profile.','', '## Contemporary non-JIT sentinels','','Four t14 non-JIT requests use archived warm initial guesses but fresh solver instances. Their first-call pipeline includes lazy setup despite the earlier unused to_function probe, so their walltime is NOT a warm comparator and is not used in speedup ratios. Callback timings and exact solutions are retained as limited contemporary checks. They do not replace the reference. All run after JIT; drift/thermal/order effects are not randomized.','','| Case | Earlier reference median [ms] | Sentinel first-call pipeline [ms] | Iterations |','|---|---:|---:|---:|']
    for r in sentinels:lines.append(f"| {r['case']} | {r['reference_pipeline_median_ms']:.3f} | {r['sentinel_pipeline_ms']:.3f} | {r['iterations']} |")
    lines+=['','## Reproduction','','Frozen protocol and exact source hashes: protocol.json. Full entry/solution/stats: candidate/trial-* and sentinel/trial-*. derivative-preflight.json records numerical checks. validation.json records source/artifact checks. No original numerical source, default configuration, archive or closed-loop trajectory is modified.','','```sh','.venv/bin/python tools/benchmark_shared_jit.py --output results/shared-jit-reproduction --phase prepare','.venv/bin/python tools/benchmark_shared_jit.py --output results/shared-jit-reproduction --phase graph --mode region','# Use documented guarded/binding adapters below;originalhess_l option was rejected before solves','# After reviewing region, repeat graph/compile-check with --mode region_area','.venv/bin/python tools/shared_jit_backend.py --output results/shared-jit-reproduction --phase benchmark','.venv/bin/python tools/summarize_shared_jit.py --output results/shared-jit-reproduction','```']
    (root/'README.md').write_text('\n'.join(lines)+'\n')
    os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'.cache/matplotlib'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(2,1,figsize=(11,8),layout='constrained');x=np.arange(8)
    for offset,key,label,col in [(-.18,'reference_pipeline_ms','Original serial profile','#667784'),(.18,'jit_pipeline_ms','Exact-derivative JIT','#14866d')]:axs[0].bar(x+offset,[r[key]['median'] for r in rows],.36,label=label,color=col)
    axs[0].axhline(200,ls=':',color='black',label='200 ms reference');axs[0].set_ylabel('Pipeline median [ms]');axs[0].legend();axs[0].set_title('Same frozen NLP, same initial guess; 3 repeats per problem')
    for offset,key,label,col in [(-.18,'reference_callbacks_ms','Original exact derivatives','#667784'),(.18,'jit_callbacks_ms','JIT exact derivatives','#14866d')]:axs[1].bar(x+offset,[sum(r[key][k]['median'] for k in ['nlp_hess_l','nlp_jac_g']) for r in rows],.36,label=label,color=col)
    labels=[r['case'].replace('smooth_lane_change','Lane').replace('speed_weave','Weave').replace('region_area','R+A').replace('region','R')+'\nt='+str(r['step']/10) for r in rows]
    for ax in axs:ax.set_xticks(x,labels,fontsize=8);ax.grid(axis='y',alpha=.2)
    axs[1].set_ylabel('Hessian + Jacobian callback medians [ms]');axs[1].legend()
    for ext in ['png','pdf']:fig.savefig(root/f'comparison.{ext}',dpi=170)
    plt.close(fig)
    shutil.copy2(__file__,root/Path(__file__).name)
    validation=dict(all32_original_acceptance_passed=True,independent_original_graph_checks=len(audits),all_entries_bitwise_equal=True,derivative_points=16,frozen_sources_unchanged=True,analysis_sha256={str(Path(__file__).relative_to(ROOT)):sha(Path(__file__))},artifacts={str(f.relative_to(root)):sha(f) for f in root.rglob('*') if f.is_file() and f.name!='validation.json' and 'build' not in f.relative_to(root).parts})
    dump(root/'validation.json',validation);print('Validated 32 requests; no additional solves.')


def protocol_case_order(root):return json.loads((root/'candidate/protocol.json').read_text())['case_order']

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();main(a.output.resolve())
