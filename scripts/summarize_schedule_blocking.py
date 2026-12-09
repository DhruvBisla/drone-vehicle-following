"""Final bounded course study: alignment and one schedule-consistency ablation."""
import argparse,json,os
from pathlib import Path
import numpy as np
from summarize_outer_feasibility import prefix_metrics
ROOT=Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'.cache/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('archive',type=Path);root=p.parse_args().archive
    protocol=json.loads((root/'protocol.json').read_text());audit=json.loads((root/'audit.json').read_text())
    baseline=ROOT/protocol['baseline_archive'];old=json.loads((baseline/'comparison.json').read_text())
    assert audit['recorded']==8 and audit['passed_data_integrity']
    comparisons=[]
    for r in audit['rows']:
        s=r['spec'];mode,arm,d=s['mode'],s['arm'],s['delay_steps']
        prior=next(x for x in old['rows'] if x['mode']==mode and x['arm']==arm and x['delay_steps']==d)
        olddir=baseline/s['path'];newdir=root/s['path']
        with np.load(olddir/'trajectory.npz') as f:aa=dict(f)
        with np.load(newdir/'trajectory.npz') as f:bb=dict(f)
        with np.load(newdir/'physics-audit.npz') as f:physics=dict(f)
        bad=np.flatnonzero(physics['max_absolute_roll_pitch_deg']>35+1e-9)
        groups=np.split(bad,np.flatnonzero(np.diff(bad)>1)+1) if len(bad) else []
        violation_events=[dict(first_sample_s=float(physics['sample_time_s'][g[0]]),last_sample_s=float(physics['sample_time_s'][g[-1]]),
                               samples=len(g),sampled_span_ms=float((g[-1]-g[0])*2),
                               maximum_violation_deg=float((physics['max_absolute_roll_pitch_deg'][g]-35).max())) for g in groups]
        steps=min(len(aa['inputs']),len(bb['inputs']))
        comparisons.append(dict(mode=mode,arm=arm,delay_steps=d,common_duration_s=steps*.1,
                                common_prefix_unblocked=prefix_metrics(aa,protocol['config'],steps),
                                common_prefix_blocked=prefix_metrics(bb,protocol['config'],steps),
                                unblocked=prior,blocked=r,actual_tilt_violation_events=violation_events,
                                violation_event_scope='Contiguous violating2ms samples; sampled span is not continuous-time duration. No tolerance added to the physical35deg bound.'))
    allrows=[]
    for r in old['rows']:
        allrows.append(dict(mode=r['mode'],arm=r['arm'],delay_steps=r['delay_steps'],metrics=r['metrics'],actual_margins=r['actual_margins']))
    for r in audit['rows']:
        s=r['spec'];allrows.append(dict(mode=s['mode'],arm=s['arm']+'-blocked',delay_steps=s['delay_steps'],metrics=r['metrics'],actual_margins=r['actual_margins']))
    result=dict(planned_new_runs=8,completed_new_runs=audit['completed'],audit_checks=audit['checks'],comparisons=comparisons,final_rows=allrows,
                physical_intervals=audit['physical_intervals'],
                scope='Single prospective opt-in input-blocking ablation. Adds equalities/restricts input-sequence feasible set; physical plant/bounds,100ms cost,weights,information and timing are unchanged. Partial runs retained; paired quality uses each pair common duration. Counts are finite deterministic development conditions. No new mechanism follows this bounded course result. All simulation uses prescribed delay, not solver-walltime-driven physics.')
    (root/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    lines=['# Final schedule-consistency ablation','',f"{audit['completed']}/8 new records complete; all8 retained. {audit['checks']:,} audit checks pass.",'',
           'The same physical parameters, bounds, weights and100ms cost remain fixed. Input-block equalities are new constraints. B/C blocks follow their common application schedule; C has zero computation latency and is a causal comparator, not a deployable delayed controller.','',
           '| Information | Arm | Schedule [ms] | Duration, old→blocked [s] | Common duration [s] | FOV loss, old→blocked [%] | Area RMS, old→blocked | Min tilt margin, old→blocked [deg] | Min depth margin, old→blocked [m] |',
           '|---|---|---:|---:|---:|---:|---:|---:|---:|']
    for c in comparisons:
        a,b=c['unblocked'],c['blocked'];am,bm=a['metrics'],b['metrics'];aq,bq=c['common_prefix_unblocked'],c['common_prefix_blocked'];ab,bb=a['actual_margins'],b['actual_margins']
        lines.append(f"| {c['mode']} | {c['arm']} | {c['delay_steps']*100} | {am['evaluated_duration_s']:.1f}→{bm['evaluated_duration_s']:.1f} | {c['common_duration_s']:.1f} | {aq['box_out_pct']:.2f}→{bq['box_out_pct']:.2f} | {aq['area_relative_error_rms']:.3f}→{bq['area_relative_error_rms']:.3f} | {ab['actual_roll_pitch_margin_deg']['minimum']:.5f}→{bb['actual_roll_pitch_margin_deg']['minimum']:.5f} | {ab['actual_center_depth_margin_m']['minimum']:.5f}→{bb['actual_center_depth_margin_m']['minimum']:.5f} |")
    lines+=['','FOV/area use matched prefix duration; actual minimum margins above use all observed samples and thus can have different exposure. Full tracking, soft outer-region departures, solve walltime, application/held-block errors and per-phase2ms actual margins are in comparison.json.','',
            '| Information | Arm | Schedule [ms] | Full duration [s] | Full box FOV loss [%] | Full soft outer max [m] | Solve median/p95 [ms] | Plan/held endpoint attitude RMS [deg] |',
            '|---|---|---:|---:|---:|---:|---:|---:|']
    for c in comparisons:
        r=c['blocked'];m=r['metrics'];w=r['waiting_and_hold']
        lines.append(f"| {c['mode']} | {c['arm']} blocked | {c['delay_steps']*100} | {m['evaluated_duration_s']:.1f} | {100*m['car_box_out_of_physical_fov_fraction']:.2f} | {m['framing_outer_region_max_violation_m']:.3f} | {m['solve_ms_median']:.1f}/{m['solve_ms_p95']:.1f} | {w['optimized_first_block_endpoint_error']['rms'][2]:.4f}/{w['held_input_first_block_endpoint_error']['rms'][2]:.4f} |")
    lines+=['','Solve walltime excludes wrapper, propagation and simulation; concurrent desktop load is uncontrolled. Historical100ms exceedance fields are nominal100ms indicators, not actual update-period deadline misses. Real-time deployment and hardware validation remain outside this course result.']
    (root/'comparison.md').write_text('\n'.join(lines)+'\n')
    colors={'A':'#bf4d40','B':'#2c70ac','C':'#3d945e','B-blocked':'#163b73','C-blocked':'#174b2e'}
    fig,axes=plt.subplots(4,2,figsize=(11.5,12),layout='constrained')
    for col,mode in enumerate(protocol['modes']):
        for arm in colors:
            rr=sorted([r for r in allrows if r['mode']==mode and r['arm']==arm],key=lambda r:r['delay_steps']);x=[r['delay_steps']*100 for r in rr]
            style='s--' if 'blocked' in arm else 'o-'
            axes[0,col].plot(x,[r['metrics']['evaluated_duration_s'] for r in rr],style,color=colors[arm],label=arm)
            for row,key in [(2,'actual_roll_pitch_margin_deg'),(3,'actual_center_depth_margin_m')]:
                axes[row,col].plot(x,[r['actual_margins'][key]['minimum'] for r in rr],style,color=colors[arm],label=arm)
            if 'blocked' in arm:
                for r in rr:
                    margin=r['actual_margins']['actual_roll_pitch_margin_deg']['minimum']
                    if margin<0:
                        axes[2,col].annotate(f'{arm}: {margin:.5f}°',(r['delay_steps']*100,margin),
                                             xytext=(-92,-29 if r['delay_steps']==3 else -42),textcoords='offset points',
                                             fontsize=8,color=colors[arm],arrowprops=dict(arrowstyle='-',color=colors[arm],lw=.7))
        cc=sorted([c for c in comparisons if c['mode']==mode],key=lambda c:(c['delay_steps'],c['arm']));x=np.arange(len(cc))
        axes[1,col].bar(x-.18,[c['common_prefix_unblocked']['box_out_pct'] for c in cc],width=.36,color='#adbbc8',label='Unblocked')
        axes[1,col].bar(x+.18,[c['common_prefix_blocked']['box_out_pct'] for c in cc],width=.36,color='#235e91',label='Blocked')
        axes[1,col].set_xticks(x,[f"{c['arm']}{c['delay_steps']*100}\n{c['common_duration_s']:.1f}s" for c in cc])
        axes[1,col].set(ylabel='Whole-box FOV loss [%]',title='Pairwise matched-duration prefixes')
        axes[0,col].set(title=mode,ylabel='Executed duration [s]',ylim=(0,19));axes[0,col].axhline(18,color='gray',ls=':',lw=1)
        for row,label in [(2,'Min actual tilt margin [deg]'),(3,'Min actual depth margin [m]')]:
            axes[row,col].set_ylabel(label);axes[row,col].axhline(0,color='black',ls='--',lw=1)
            axes[row,col].set_title('Full observed coverage; partial runs have unequal exposure',fontsize=9)
        for row in [0,2,3]:axes[row,col].set_xticks([0,100,200,300]);axes[row,col].set_xlabel('Schedule label [ms]; C latency=0')
        for ax in axes[:,col]:ax.grid(axis='y',alpha=.2);ax.legend(ncol=3,fontsize=7)
    fig.suptitle('Final course study: application alignment and schedule-consistent inputs\nFull/partial coverage retained;2ms actual margins are sampled diagnostics')
    for ext in ['png','pdf']:fig.savefig(root/f'comparison.{ext}',dpi=160)
    plt.close(fig);print(json.dumps({k:result[k] for k in ['planned_new_runs','completed_new_runs','audit_checks','physical_intervals']}))


if __name__=='__main__':main()
