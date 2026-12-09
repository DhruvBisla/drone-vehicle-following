"""Matched delay/cadence comparison with partial coverage and actual bounds explicit."""
import argparse, hashlib, json, os
from pathlib import Path
import numpy as np
from summarize_outer_feasibility import prefix_metrics
ROOT=Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'.cache/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def read(path):return json.loads(path.read_text())


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('archive',type=Path);root=p.parse_args().archive
    protocol=read(root/'protocol.json');audit=read(root/'audit.json');oldroot=ROOT/protocol['baseline_archive'];old=read(oldroot/'audit.json')
    assert audit['recorded']==18 and audit['passed_data_integrity'] and old['recorded']==8 and old['passed_data_integrity']
    for f,h in protocol['baseline_data_sha256'].items():assert hashlib.sha256((oldroot/f).read_bytes()).hexdigest()==h
    lookup={};rows=[];arrays={}
    for mode in protocol['modes']:
        for arm in ['A','B','C','D']:
            for d in (range(2,4) if arm=='D' else range(4)):
                if arm=='A':
                    r=next(r for r in old['rows'] if r['metrics']['information_mode']==mode and r['metrics']['prescribed_delay_steps']==d)
                    directory=oldroot/mode/f'delay-{d}'
                else:
                    r=next(r for r in audit['rows'] if r['spec']['mode']==mode and r['spec']['delay_steps']==d and r['spec']['arm']==('B' if d==0 else arm))
                    directory=root/r['spec']['path']
                with np.load(directory/'trajectory.npz') as f:a=dict(f)
                key=(mode,arm,d);arrays[key]=a;m=r['metrics'];w=r.get('waiting_and_hold')
                row=dict(mode=mode,arm=arm,delay_steps=d,nominal_delay_ms=d*100,
                         actual_latency_ms=0 if arm=='C' else d*100,update_period_ms=max(1,d)*100,
                         source=str(directory.relative_to(ROOT) if directory.is_absolute() else directory),
                         shared_zero=(d==0 and arm in ['B','C']),metrics=m,actual_margins=r['actual_margins'],
                         waiting_and_hold=w,stop_status=[e['solver'].get('return_status',e['solver'].get('reason')) for e in r['rejected_decisions']],
                         runtime=dict(median_solve_ms=m['solve_ms_median'],p95_solve_ms=m['solve_ms_p95'],max_solve_ms=m['solve_ms_max'],
                                      nominal_100ms_exceedance_fraction=m['solve_deadline_exceedance_fraction'],
                                      scope='Solve plus solver validation only; excludes wrapper/held-state propagation, simulation and logging. Desktop wall time is metadata, not the prescribed latency or a real-time guarantee. Nominal 100ms exceedance is not a schedule-specific deadline miss.'))
                lookup[key]=row;rows.append(row)
    # Compare A/B/C on one common prefix per information mode; retain full records separately.
    common=[];contrasts=[]
    for mode in protocol['modes']:
        selected=[r for r in rows if r['mode']==mode and r['arm'] in ['A','B','C']]
        steps=min(r['metrics']['executed_steps'] for r in selected)
        common.append(dict(mode=mode,steps=steps,duration_s=steps*.1,rows=[dict(arm=r['arm'],delay_steps=r['delay_steps'],quality=prefix_metrics(arrays[mode,r['arm'],r['delay_steps']],protocol['config'],steps)) for r in selected]))
        for d in range(1,4):
            for arms in ([('B','A'),('B','C')] if d==1 else [('B','A'),('B','D'),('D','A'),('B','C')]):
                steps=min(lookup[mode,arm,d]['metrics']['executed_steps'] for arm in arms)
                contrasts.append(dict(mode=mode,delay_steps=d,arms=list(arms),steps=steps,duration_s=steps*.1,
                                      quality={arm:prefix_metrics(arrays[mode,arm,d],protocol['config'],steps) for arm in arms}))
    counts={arm:dict(full=sum(r['metrics']['completed'] for r in rows if r['arm']==arm),conditions=sum(r['arm']==arm for r in rows)) for arm in ['A','B','C','D']}
    result=dict(new_runs=18,new_completed=audit['completed'],arm_counts=counts,common_prefix=common,pairwise_common_prefix=contrasts,rows=rows,
                audit_checks=audit['checks'],new_physical_intervals=audit['applied_control_intervals'],
                scope='A reuses eight frozen records. B/C reuse each new full zero-delay record; C has zero latency but matched first application and update cadence. D covers only200/300ms. Counts are conditions, not independent stochastic replicates. Do not infer safety or universal robustness from completion; actual2ms state bounds and soft-region/visibility metrics are separate. B-D isolates application alignment as a package (state and target time); D-A isolates physical-time warm alignment. No move blocking in these runs.')
    (root/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    lines=['# Application-time alignment: frozen matched comparison','',
           f"New physical records: {audit['completed']}/18 full. Condition counts with shared zeros: "+'; '.join(f"{a} {v['full']}/{v['conditions']}" for a,v in counts.items())+'.','',
           'A: stale + legacy warm shift. B: application alignment + physical-time warm shift. C: fresh feedback, zero latency, matched cadence and first application. D: stale + physical-time warm shift. All keep the original unblocked100ms input plan.','',
           '| Information | Arm | Schedule [ms] | Duration [s] | Box outside FOV [%] | Area RMS | Standoff RMS [m] | Soft outer max [m] | Min actual tilt margin [deg] | Min depth margin [m] |',
           '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for r in rows:
        m=r['metrics'];b=r['actual_margins']
        lines.append(f"| {r['mode']} | {r['arm']} | {r['nominal_delay_ms']} | {m['evaluated_duration_s']:.1f} | {100*m['car_box_out_of_physical_fov_fraction']:.2f} | {m['framing_area_relative_error_rms_valid_only']:.3f} | {m['framing_center_standoff_rmse_m']:.3f} | {m['framing_outer_region_max_violation_m']:.3f} | {b['actual_roll_pitch_margin_deg']['minimum']:.5f} | {b['actual_center_depth_margin_m']['minimum']:.5f} |")
    lines+=['','Full-record quality above has unequal duration. Pairwise same-duration comparisons and per-information global common prefixes are in comparison.json. Common prefixes across A/B/C delays: '+', '.join(f"{c['mode']} {c['duration_s']:.1f}s" for c in common)+'.','',
            'Negative actual margins mean sampled violation, independently of successful solver termination. Actual phase diagnostics distinguish initial hover, old input executing while the next result is pending, and no pending job. Predicted20ms waiting margins are not enforced constraints or a2ms safety audit.','',
            'Wall-time solve/validation measurements exclude wrapper and propagation overhead. The old deadline field is labeled nominal100ms exceedance here; it does not establish actual-period deadline misses or real-time operation.']
    (root/'comparison.md').write_text('\n'.join(lines)+'\n')
    fig,axes=plt.subplots(4,2,figsize=(11,12),layout='constrained');colors=dict(A='#c55343',B='#2168ac',C='#32915e',D='#9360a6')
    for col,mode in enumerate(protocol['modes']):
        commonrows=next(c for c in common if c['mode']==mode)
        for arm in ['A','B','C','D']:
            rr=[r for r in rows if r['mode']==mode and r['arm']==arm];xs=[r['nominal_delay_ms'] for r in rr]
            axes[0,col].plot(xs,[r['metrics']['evaluated_duration_s'] for r in rr],'o-',color=colors[arm],label=arm)
            if arm!='D':
                cr=[r for r in commonrows['rows'] if r['arm']==arm]
                axes[1,col].plot([r['delay_steps']*100 for r in cr],[r['quality']['box_out_pct'] for r in cr],'o-',color=colors[arm],label=arm)
            for row,key in [(2,'actual_roll_pitch_margin_deg'),(3,'actual_center_depth_margin_m')]:
                axes[row,col].plot(xs,[r['actual_margins'][key]['minimum'] for r in rr],'o-',color=colors[arm],label=arm)
        axes[0,col].set(title=mode,ylabel='Executed duration [s]',ylim=(0,19));axes[0,col].axhline(18,color='gray',ls=':',lw=1)
        axes[1,col].set(title=f"Common first {commonrows['duration_s']:.1f}s",ylabel='Whole box outside FOV [%]')
        axes[2,col].set(ylabel='Min actual tilt margin [deg]');axes[3,col].set(ylabel='Min actual depth margin [m]')
        for row in [2,3]:axes[row,col].axhline(0,color='black',ls='--',lw=1)
        for ax in axes[:,col]:ax.set_xticks([0,100,200,300]);ax.set_xlabel('Schedule label [ms]; C latency=0');ax.grid(alpha=.2);ax.legend(ncol=4,fontsize=8)
    fig.suptitle('Application-time alignment: completion, framing and sampled actual bounds\nUnchanged plant/cost/bounds; partial full-record margins retained; no move blocking')
    for ext in ['png','pdf']:fig.savefig(root/f'comparison.{ext}',dpi=160)
    plt.close(fig)
    print(json.dumps(dict(counts=counts,new_runs=18,new_completed=audit['completed'],checks=audit['checks'])))


if __name__=='__main__':main()
