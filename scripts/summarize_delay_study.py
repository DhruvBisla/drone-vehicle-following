"""Separate coverage, equal-duration quality, and actual physics-rate margins."""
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
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('archive',type=Path);a=p.parse_args();root=a.archive
    audit=json.loads((root/'audit.json').read_text());protocol=json.loads((root/'protocol.json').read_text())
    assert audit['recorded']==protocol['conditions']==8 and audit['passed_data_integrity']
    common=[]
    for mode in protocol['modes']:
        rows=[r for r in audit['rows'] if r['metrics']['information_mode']==mode]
        steps=min(r['metrics']['executed_steps'] for r in rows)
        values=[]
        for row in rows:
            d=row['metrics']['prescribed_delay_steps'];directory=root/mode/f'delay-{d}'
            with np.load(directory/'trajectory.npz') as f:arrays=dict(f)
            values.append(dict(delay_steps=d,metrics=prefix_metrics(arrays,protocol['config'],steps)))
        common.append(dict(mode=mode,common_steps=steps,common_duration_s=steps*protocol['config']['dt'],quality=values))
    record=dict(planned=8,completed=audit['completed'],physical_control_intervals=audit['physical_control_intervals'],
                common_prefix_comparisons=common,rows=audit['rows'],
                scope='All delay values frozen before execution. Full observed metrics have differing coverage; equal-prefix quality is separate. No controller tuning, future-state leakage or walltime-derived latency.')
    (root/'comparison.json').write_text(json.dumps(record,indent=2,allow_nan=False)+'\n')
    lines=['# Prescribed computation-delay comparison','',f"{record['completed']}/8 complete; all8 planned records retained.",'',
           'All rows use the same 13-state smoothed predictor, hard-clipped plant, cost and constraints. One job in flight; zero-order hold until result arrival. Positive delays are total prescribed latency including any retry. State/plan delay compensation is not enabled.','',
           '| Information | Delay [ms] | Physical steps | Applied updates | Full box outside FOV | Full area RMS | Standoff RMS [m] | Soft outer max [m] | Actual tilt overrun [deg, 2 ms] | Max source age [s] |',
           '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for r in audit['rows']:
        m=r['metrics'];over=r['actual_margins']['actual_roll_pitch_margin_deg']['maximum_violation']
        lines.append(f"| {m['information_mode']} | {1000*m['prescribed_delay_s']:.0f} | {m['executed_steps']}/180 | {m['applied_updates']} | {100*m['car_box_out_of_physical_fov_fraction']:.2f}% | {m['framing_area_relative_error_rms_valid_only']:.3f} | {m['framing_center_standoff_rmse_m']:.3f} | {m['framing_outer_region_max_violation_m']:.3f} | {over:.5f} | {m['active_car_message_age_max_s']:.2f} |")
    lines+=['','Physical coverage and update count differ: held inputs continue moving the plant even without a fresh accepted decision. Every failure stops at its scheduled result-availability time. No failed input is applied. Initial hover intervals have no observation-age value.','',
            'Common-prefix comparison durations: '+', '.join(f"{x['mode']}: {x['common_duration_s']:.1f}s" for x in common)+'. Full-record metrics above must not be compared as if duration were equal. Detailed common-prefix quality and actual altitude/speed/center-depth margins are in `comparison.json`.','',
            'Both zero-delay full trajectories and all original arrays match the earlier audited matrix bitwise. Fresh 100ms-held-input and 2ms-sampled reintegration check all actual physics, including waiting intervals. The table is a latency-sensitivity experiment, not a real-time benchmark or hardware validation.']
    (root/'comparison.md').write_text('\n'.join(lines)+'\n')
    fig,axes=plt.subplots(2,2,figsize=(11,7),layout='constrained')
    colors=['#1f77b4','#db7634','#2e8b57','#a04f9c']
    for i,mode in enumerate(protocol['modes']):
        rows=[r for r in audit['rows'] if r['metrics']['information_mode']==mode]
        xs=[1000*r['metrics']['prescribed_delay_s'] for r in rows]
        ys=[r['metrics']['evaluated_duration_s'] for r in rows]
        axes[0,0].plot(xs,ys,'o-',label=mode)
        values=common[i]['quality'];axes[0,1].plot(xs,[x['metrics']['box_out_pct'] for x in values],'o-',label=f'{mode}: common {common[i]["common_duration_s"]:.1f}s')
        for color,r in zip(colors,rows):
            d=r['metrics']['prescribed_delay_steps']
            with np.load(root/mode/f'delay-{d}'/'physics-audit.npz') as f:
                axes[1,i].plot(f['sample_time_s'],f['max_absolute_roll_pitch_deg'],color=color,label=f'{d*100}ms')
        axes[1,i].axhline(35,color='#444444',ls='--',lw=1)
        axes[1,i].set(title=mode,xlabel='Physical time [s]',ylabel='Actual max(|roll|, |pitch|) [deg]',xlim=(0,18))
        axes[1,i].legend(fontsize=8,ncol=2)
    axes[0,0].axhline(18,color='#444444',ls=':',lw=1)
    axes[0,0].set(xlabel='Prescribed total latency [ms]',ylabel='Executed physical duration [s]',title='Completion, with partial runs retained',ylim=(0,19))
    axes[0,1].set(xlabel='Prescribed total latency [ms]',ylabel='Whole car outside FOV [%]',title='Framing on equal-duration prefixes')
    for ax in axes.flat:ax.grid(alpha=.2)
    for ax in axes[0]:ax.legend(fontsize=8)
    fig.suptitle('Computation latency: plant continues under the held command\nFixed controller/plant; prescribed latency, not measured wall time',fontsize=13)
    for ext in ['png','pdf']:fig.savefig(root/f'comparison.{ext}',dpi=170)
    plt.close(fig)


if __name__=='__main__':main()
