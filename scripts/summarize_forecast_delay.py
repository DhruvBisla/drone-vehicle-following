"""Within200ms matched comparison; zero-delay records are explicitly context only."""
import argparse,json,os
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'.cache/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from summarize_forecast_transfer import windows,ROUTES,MODES,COLORS,LABELS


def main():
    p=argparse.ArgumentParser();p.add_argument('archive',type=Path);root=p.parse_args().archive.resolve()
    audit=json.loads((root/'audit.json').read_text());protocol=json.loads((root/'protocol.json').read_text());assert audit['recorded']==4 and audit['passed_data_integrity']
    arrays={};lookup={};rows=[];pairs=[]
    for r in audit['rows']:
        s=r['spec'];key=(s['route'],s['mode']);lookup[key]=r
        with np.load(root/s['path']/'trajectory.npz') as f:arrays[key]=dict(f)
        m=r['metrics']
        rows.append(dict(route=s['route'],mode=s['mode'],completed=m['completed'],duration_s=m['evaluated_duration_s'],applied_updates=m['applied_updates'],initial_hover_intervals=m['initial_hover_intervals'],
                         windows=windows(arrays[key],s['config'],m['executed_steps']),actual_margins=r['actual_margins'],waiting_and_hold=r['waiting_and_hold'],blocks=r['blocks'],
                         forecast_errors=r['pattern_reference_audit'],solve_ms_median=m['solve_ms_median'],solve_ms_p95=m['solve_ms_p95'],solve_ms_max=m['solve_ms_max'],nominal100ms_exceedance_fraction=m['solve_deadline_exceedance_fraction'],
                         solve200ms_exceedance_fraction=float(np.mean([e['solver']['solve_ms']>200 for e in json.loads((root/s['path']/'decisions.json').read_text())])),
                         outer_region_outside_fraction=m['framing_outer_region_outside_fraction'],rejected_decisions=r['rejected_decisions']))
    for route in ROUTES:
        end=min(len(arrays[route,m]['inputs']) for m in MODES)
        pairs.append(dict(route=route,common_duration_s=end*.1,windows={mode:windows(arrays[route,mode],lookup[route,mode]['spec']['config'],end) for mode in MODES}))
    context=json.loads((ROOT/protocol['context_archive']/'comparison.json').read_text())
    result=dict(planned=4,recorded=4,completed=audit['completed'],checks=audit['checks'],rows=rows,common_prefix_pairs=pairs,zero_delay_context=context['rows'],effective_forecast_settings=protocol['effective_forecast_settings'],scope=protocol['evaluation'])
    (root/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    fmt=lambda x:'—' if x is None else f'{x:.4f}'
    lines=['# Forecast plus200ms execution package','',f"{audit['completed']}/4 complete; {audit['checks']:,} checks pass. Primary comparison: CV vs CTRV within the same200ms aligned/blocked package.",'',
           '| Route | Forecast | Duration [s] | Updates | Bearing RMS full/startup/continuation [deg] | Full position RMS [m] | FOV loss [%] | Area RMS | Min actual tilt/depth [deg/m] |',
           '|---|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in rows:
        w=r['windows'];b=r['actual_margins']
        lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {r['duration_s']:.1f} | {r['applied_updates']} | {'/'.join(fmt(w[k]['bearing_rmse_deg']) for k in ['full','startup','continuation'])} | {fmt(w['full']['position_rmse_m'])} | {fmt(w['full']['fov_loss_pct'])} | {fmt(w['full']['common_area_relative_error_rms'])} | {b['actual_roll_pitch_margin_deg']['minimum']:.3f}/{b['actual_center_depth_margin_m']['minimum']:.3f} |")
    lines+=['','Actual margins use full observed2ms coverage, potentially unequal for failures. FOV/area use100ms samples. Startup0<=t<4; continuation4<=t<=end is not steady state. Shared-prefix metrics below are primary for pairwise quality comparisons.','',
            '| Route | Shared duration [s] | Forecast | Window | Bearing RMS [deg] | Position RMS [m] | FOV loss [%] | Area RMS | Acceleration-command change RMS [m/s³] |',
            '|---|---:|---|---|---:|---:|---:|---:|---:|']
    for pair in pairs:
        for mode in MODES:
            for name,w in pair['windows'][mode].items():lines.append(f"| {pair['route']} | {pair['common_duration_s']:.1f} | {LABELS[mode]} | {name} | {fmt(w['bearing_rmse_deg'])} | {fmt(w['position_rmse_m'])} | {fmt(w['fov_loss_pct'])} | {fmt(w['common_area_relative_error_rms'])} | {fmt(w['acceleration_command_change_rms_mps3'])} |")
    lines+=['','Command change uses differences of actually held100ms inputs divided by100ms, including zeros inside200ms holds; it is not physical jerk.','',
            '| Route | Forecast | Application position RMS/max [m] | Application attitude RMS/max [deg] | Accepted block equality max | Solve median/p95 [ms] |',
            '|---|---|---:|---:|---:|---:|']
    for r in rows:
        e=r['waiting_and_hold']['application_error']
        lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {e['rms'][0]:.6f}/{e['maximum'][0]:.6f} | {e['rms'][2]:.6f}/{e['maximum'][2]:.6f} | {r['blocks']['maximum_accepted_input_equality_residual']:.3g} | {r['solve_ms_median']:.1f}/{r['solve_ms_p95']:.1f} |")
    lines+=['','Waiting errors compare20ms predictor samples against fresh2ms physical replay; application is the waiting endpoint. All13 states include body omega and persistent yaw reference. Waiting constraints are diagnostic only; actual phase margins are recorded separately. All accepted block equalities are included in the solver residual gate.','',
            '## Zero-delay context only','', 'The following records differ in latency, update cadence and blocking together. Their difference is not a pure latency effect. No new zero-delay runs were executed.','',
            '| Route | Forecast | Zero-delay duration [s] | Full bearing RMS [deg] | Full FOV loss [%] |', '|---|---|---:|---:|---:|']
    for r in context['rows']:
        w=r['full_observed_windows']['full'];lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {r['duration_s']:.1f} | {w['bearing_rmse_deg']:.4f} | {w['fov_loss_pct']:.2f} |")
    lines+=['','Effective communication delay0/drop0/pub1; prescribed computation wait200ms/update200ms; N20 at100ms withq2 blocks. Initial hover0–0.2s. Frozen submission forecast has23 states;21 are sliced fromapplication onward. Source config fields are overridden by injected channels. Solver walltime includes concurrent-job contention and excludes wrapper overhead; prescribed timing is not achieved real-time performance.']
    (root/'comparison.md').write_text('\n'.join(lines)+'\n')
    fig,axes=plt.subplots(3,2,figsize=(12,9),layout='constrained')
    for col,route in enumerate(ROUTES):
        for mode in MODES:
            a=arrays[route,mode];t=np.arange(len(a['drone']))*.1;target=lookup[route,mode]['metrics']['pattern_metrics']['common_area_target']
            axes[0,col].plot(t,np.rad2deg(a['pattern_bearing_error_rad']),color=COLORS[mode],label=LABELS[mode])
            axes[1,col].plot(t,a['pattern_position_error_m'],color=COLORS[mode]);axes[2,col].plot(t,a['framing_ellipsoid_area']/target,color=COLORS[mode])
        axes[0,col].set(title=route.replace('_',' '),ylabel='Signed bearing error [deg]');axes[0,col].axhline(0,color='k',ls=':',lw=1);axes[0,col].legend(fontsize=8)
        axes[1,col].set(ylabel='Requested-position error [m]');axes[2,col].set(ylabel='Area / common rear target');axes[2,col].axhline(1,color='k',ls=':',lw=1)
        for ax in axes[:,col]:ax.set(xlabel='Physical time [s]',xlim=(0,18));ax.grid(alpha=.2);ax.axvspan(0,.2,color='gray',alpha=.15);ax.axvline(4,color='gray',ls=':',lw=1)
    fig.suptitle('Within200ms: same application alignment and blocked-input controller\nSaved states only; shaded initial hover0–0.2s; no future truth in either forecast')
    for ext in ['png','pdf']:fig.savefig(root/f'tracking.{ext}',dpi=170)
    plt.close(fig)
    fig,axes=plt.subplots(3,2,figsize=(12,9),layout='constrained')
    for col,route in enumerate(ROUTES):
        for mode in MODES:
            r=lookup[route,mode];records=r['waiting_and_hold']['records'];t=[e['ready_step']*.1 for e in records]
            axes[0,col].plot(t,[e['application_error']['rms'][0] for e in records],color=COLORS[mode],label=LABELS[mode])
            axes[1,col].plot(t,[e['application_error']['rms'][2] for e in records],color=COLORS[mode])
            with np.load(root/r['spec']['path']/'physics-audit.npz') as f:axes[2,col].plot(f['sample_time_s'],35-f['max_absolute_roll_pitch_deg'],color=COLORS[mode])
        axes[0,col].set(title=route.replace('_',' '),ylabel='Application position error [m]');axes[0,col].legend(fontsize=8)
        axes[1,col].set(ylabel='Application SO(3) error [deg]');axes[2,col].set(ylabel='Actual tilt margin [deg]');axes[2,col].axhline(0,color='k',ls=':',lw=1)
        for ax in axes[:,col]:ax.set(xlabel='Physical time [s]',xlim=(0,18));ax.grid(alpha=.2)
    fig.suptitle('Committed-input waiting prediction versus fresh hard-plant replay\nActual tilt margin checked every2ms; finite samples are not a safety proof')
    for ext in ['png','pdf']:fig.savefig(root/f'timing.{ext}',dpi=170)
    plt.close(fig)
    print(json.dumps({k:result[k] for k in ['recorded','completed','checks']}))


if __name__=='__main__':main()
