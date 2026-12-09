"""Set-objective execution-package evidence; zero-delay archive is context only."""
import argparse,json,os
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'.cache/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from run_set_delay import ROUTES,MODES,verify
from run_set_objective_study import windows
from drone_following.framing import reference_areas
from summarize_set_objective import COLORS,LABELS


def main():
    p=argparse.ArgumentParser();p.add_argument('archive',type=Path);root=p.parse_args().archive.resolve()
    audit=json.loads((root/'audit.json').read_text());protocol=json.loads((root/'protocol.json').read_text());verify(protocol)
    assert audit['recorded']==4 and audit['passed_data_integrity']
    arrays={};lookup={};rows=[];pairs=[];contexts=[];prior=ROOT/protocol['context_archive']
    for r in audit['rows']:
        s=r['spec'];key=(s['route'],s['mode']);lookup[key]=r
        with np.load(root/s['path']/'trajectory.npz') as f:arrays[key]=dict(f)
        m=r['metrics'];costs=r['objective_audit']['plans'];costkeys=[k for k in costs[0] if k not in ('step','time_s','total')]
        rows.append(dict(route=s['route'],mode=s['mode'],completed=m['completed'],duration_s=m['evaluated_duration_s'],applied_updates=m['applied_updates'],full_observed_windows=windows(arrays[key],s['config']),actual_margins=r['actual_margins'],
            solve_ms_median=m['solve_ms_median'],solve_ms_p95=m['solve_ms_p95'],solve_ms_max=m['solve_ms_max'],nominal100ms_exceedance_fraction=m['solve_deadline_exceedance_fraction'],
            prescribed200ms_exceedance_fraction=float(np.mean([e['solver']['solve_ms']>.2*1000 for e in json.loads((root/s['path']/'decisions.json').read_text())])),
            objective_components_mean_over_accepted_horizons={k:float(np.mean([v[k] for v in costs])) for k in costkeys},max_objective_reconstruction_error=r['objective_audit']['max_objective_discrepancy'],
            blocks=r['blocks'],waiting={k:v for k,v in r['waiting_and_hold'].items() if k!='records'},rejected_decisions=r['rejected_decisions']))
        with np.load(prior/s['path']/'trajectory.npz') as f:old=dict(f)
        end=min(len(old['inputs']),len(arrays[key]['inputs']))*.1
        contexts.append(dict(route=s['route'],mode=s['mode'],common_duration_s=end,zero_delay=windows(old,s['config'],end),execution_package200ms=windows(arrays[key],s['config'],end),scope='Latency,updatecadence,inputsubset change together. Context,not isolated latency effect.'))
    for route in ROUTES:
        end=min(len(arrays[route,mode]['inputs']) for mode in MODES)*.1
        pairs.append(dict(route=route,common_duration_s=end,windows={mode:windows(arrays[route,mode],lookup[route,mode]['spec']['config'],end) for mode in MODES}))
    result=dict(planned=4,completed=audit['completed'],checks=audit['checks'],physical_intervals=audit['physical_intervals'],rows=rows,common_prefix_comparisons=pairs,zero_delay_context=contexts,effective_forecast_settings=protocol['effective_forecast_settings'],
        scope='Within200ms region vs region_area under common B applicationalignment/warmshift/q2blocks. Full/startup/continuation frozen;actual2ms margins. No fixedpoint RMSE ranking,purelatency,safety,hardware orrealtime claim.')
    (root/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');fmt=lambda x:'—' if x is None else f'{x:.4f}'
    lines=['# Set-based viewpoint selection with delayed application','',f"{audit['completed']}/4 complete; {audit['checks']:,} independent checks pass over {audit['physical_intervals']} physical input intervals.",'',
        '## Which objective provides the useful framing tradeoff at 200 ms?','',
        'All four complete18s with zero sampled whole-box FOV loss/outer excursion and positive2ms hard-state margins. Area regularization improves lane-change center/area/preferred membership and slightly reduces command variation. On weave it worsens center/area/preferred distance and increases command variation; this adverse outcome persists beyond startup. The execution package supports both finite trajectories, not a universally best objective.','',
        'Primary comparisons are between the two objectives within each route under the identical200ms execution package. Both share the relative-velocity regularizer and causal CTRV. Different closed-loop outcomes are not evaluated by a common total optimization objective or a fixed-point tracking error.','',
        '| Route | Objective | Duration [s] | Updates | Center RMS | Area relative RMS | Preferred distance RMS [m] | Preferred outside [%] | Whole-box FOV loss [%] | Command-change RMS [m/s³] |',
        '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for r in rows:
        w=r['full_observed_windows']['full'];lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {r['duration_s']:.1f} | {r['applied_updates']} | {fmt(w['center_image_rms'])} | {fmt(w['area_relative_error_rms'])} | {fmt(w['preferred_distance_rms_m'])} | {fmt(w['preferred_out_pct'])} | {fmt(w['box_out_pct'])} | {fmt(w['acceleration_command_change_rate_rms_mps3'])} |")
    lines+=['','Camera/region metrics use100ms actual-state samples and the common unguarded body-center local-Jacobian area target0.017493216599137724. The optimizer uses guarded target0.017229992083657594 consistently with its depth guard. Neither area is an exact silhouette. Command change is actual held-input difference per100ms, including zero changes inside a200ms hold; it is not physical jerk.','',
        '## Do actual bounds hold during waiting as well as execution?','',
        '| Route | Objective | Min altitude margin [m] | Speed margin [m/s] | Roll/pitch margin [deg] | Center-depth margin [m] | Soft outer max excursion [m] |',
        '|---|---|---:|---:|---:|---:|---:|']
    for r in rows:
        b=r['actual_margins'];w=r['full_observed_windows']['full'];lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {b['actual_altitude_margin_m']['minimum']:.4f} | {b['actual_speed_margin_mps']['minimum']:.4f} | {b['actual_roll_pitch_margin_deg']['minimum']:.4f} | {b['actual_center_depth_margin_m']['minimum']:.4f} | {w['outer_max_excursion_m']:.4f} |")
    lines+=['','These margins cover each full observed2ms hard-plant replay, separately from20ms waiting-prediction diagnostics. Vehicle-center depth interpolates recorded100ms car positions. Phase margins are in comparison.json: initial hover, pending after first apply, and no pending after first apply. Physical execution continues during pending periods; waiting and execution overlap after bootstrap. No continuous safety/recursive-feasibility guarantee follows.','',
        '| Route | Objective | Application position RMS error [m] | Application attitude RMS / max [deg] | Max accepted input-block residual |',
        '|---|---|---:|---:|---:|']
    for r in rows:
        w=r['waiting']['application_error'];lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {w['rms'][0]:.7f} | {w['rms'][2]:.5f} / {w['maximum'][2]:.5f} | {r['blocks']['maximum_accepted_input_equality_residual']:.3g} |")
    lines+=['','Waiting application errors compare held-input drone prediction against fresh MuJoCo truth. They do not measure car-forecast or hardware error. The q2 block constraints align the planned first action duration with actual application cadence.','',
        '## Are differences confined to startup?','',
        '| Route | Objective | Window | Center RMS | Area RMS | Preferred distance RMS [m] | Command-change RMS [m/s³] |',
        '|---|---|---|---:|---:|---:|---:|']
    for pair in pairs:
        for mode in MODES:
            for name,w in pair['windows'][mode].items():
                if w is not None:lines.append(f"| {pair['route']} | {LABELS[mode]} | {name} | {fmt(w['center_image_rms'])} | {fmt(w['area_relative_error_rms'])} | {fmt(w['preferred_distance_rms_m'])} | {fmt(w['acceleration_command_change_rate_rms_mps3'])} |")
    lines+=['','Frozen windows: full0..18,startup0<=t<4,continuation4<=t<=18; continuation is not steady state. Pair windows use common physical coverage; full observed coverage is reported separately.','',
        '## Context: what changes when the execution package is introduced?','',
        '| Route | Objective | Shared duration [s] | Center RMS0ms / package200ms | Area RMS0ms / package200ms | Command-change RMS0ms / package200ms |',
        '|---|---|---:|---:|---:|---:|']
    for r in contexts:
        a=r['zero_delay']['full'];b=r['execution_package200ms']['full'];lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {r['common_duration_s']:.1f} | {a['center_image_rms']:.4f} / {b['center_image_rms']:.4f} | {a['area_relative_error_rms']:.4f} / {b['area_relative_error_rms']:.4f} | {a['acceleration_command_change_rate_rms_mps3']:.4f} / {b['acceleration_command_change_rate_rms_mps3']:.4f} |")
    lines+=['','This is package context only: prescribed computation latency,control update period and input-block feasible subset all change. It cannot identify an isolated latency effect. The former six-case archive remains unchanged.','',
        '## Numerical costs and runtime','',
        '| Route | Objective | Mean preferred cost | Relative-velocity cost | Center cost | Area cost |',
        '|---|---|---:|---:|---:|---:|']
    for r in rows:
        c=r['objective_components_mean_over_accepted_horizons'];lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {c['position_or_region']:.5f} | {c['relative_velocity']:.5f} | {c['image_center']:.5f} | {c['image_area']:.5f} |")
    lines+=['','These independently reconstructed accepted-horizon costs include terminal factors and optimized slacks, not realized cumulative costs. Different objectives have different meanings; total costs are not used to rank them. Adding area weight does not guarantee lower closed-loop physical area error.','',
        '| Route | Objective | Solve median / p95 / max [ms] | Above nominal100ms [%] | Above prescribed200ms [%] |',
        '|---|---|---:|---:|---:|']
    for r in rows:lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {r['solve_ms_median']:.1f} / {r['solve_ms_p95']:.1f} / {r['solve_ms_max']:.1f} | {100*r['nominal100ms_exceedance_fraction']:.1f} | {100*r['prescribed200ms_exceedance_fraction']:.1f} |")
    lines+=['','Two offline route workers ran concurrently. Solver walltime excludes wrapper overhead and is machine/load dependent. Comparing walltime against100/200ms is descriptive; the simulation injects prescribed delay independently and does not demonstrate real-time deadlines. Communication is ideal immediate100ms,zero loss. Pending plans use frozen submission data,including the bootstrapzero rate only for the first packet.','',
        'The four conditions exhaust this bounded follow-up. No weight adjustment,otherdelay,newroute,default switch or additional mechanism is justified automatically. Actual trajectories drive the figures and any later demo; prediction plans are distinct. Course conclusions must retain preferred/outer excursions,partial runs,physical margins and adverse framing tradeoffs.']
    (root/'comparison.md').write_text('\n'.join(lines)+'\n')
    fig,axes=plt.subplots(2,2,figsize=(12,9),layout='constrained')
    for col,route in enumerate(ROUTES):
        cfg=lookup[route,'region']['spec']['config'];bounds=cfg['framing_mpc']['following_region'];nom=np.array([-12.,0.,12*np.tan(np.deg2rad(25))])
        for row,j in enumerate([1,2]):
            ax=axes[row,col]
            for kind,style,color in [('outer','--','#8c7382'),('preferred','-','#bdc7cc')]:
                lo=bounds[kind+'_min'];hi=bounds[kind+'_max'];ax.add_patch(Rectangle((lo[0],lo[j]),hi[0]-lo[0],hi[j]-lo[j],fill=kind=='preferred',facecolor='#edf1f3',edgecolor=color,ls=style,lw=1.2,label=kind+' (soft)'))
            for mode in MODES:
                r=arrays[route,mode]['framing_relative_position'];ax.plot(r[:,0],r[:,j],color=COLORS[mode],label=LABELS[mode],lw=1.7);ax.scatter(r[-1,0],r[-1,j],color=COLORS[mode],s=22,marker='s',zorder=5)
            ax.scatter(nom[0],nom[j],marker='*',s=85,color='black',label='Common initial / nominal rear',zorder=6)
            ax.set(xlim=(-26,-2),ylim=(-13,13) if j==1 else (2,16),xlabel='Car-frame x [m]',ylabel='Car-frame y [m]' if j==1 else 'Height above car center [m]',title=route.replace('_',' ') if row==0 else None);ax.grid(alpha=.16)
            if row==0:ax.legend(fontsize=7,loc='lower left',ncol=2)
            ins=ax.inset_axes([.045,.55,.41,.40]);ins.set_facecolor('#ffffff')
            lo=bounds['preferred_min'];hi=bounds['preferred_max'];ins.add_patch(Rectangle((lo[0],lo[j]),hi[0]-lo[0],hi[j]-lo[j],facecolor='#edf1f3',edgecolor='#bdc7cc',lw=.7))
            for mode in MODES:
                r=arrays[route,mode]['framing_relative_position'];ins.plot(r[:,0],r[:,j],color=COLORS[mode],lw=1.1);ins.scatter(r[-1,0],r[-1,j],color=COLORS[mode],s=9,marker='s')
            ins.scatter(nom[0],nom[j],marker='*',s=30,color='black');ins.set(xlim=(-16,-9),ylim=(-4.8,4.8) if j==1 else (5,7.8));ins.tick_params(labelsize=6);ins.set_title('Same full trajectory: zoom',fontsize=7)
    fig.suptitle('Set-based camera placement with 200 ms execution\nActual saved states, full18s; squares mark final positions; both share relative-motion cost, alignment and q2 blocks')
    for ext in ['png','pdf']:fig.savefig(root/f'viewpoints.{ext}',dpi=180)
    plt.close(fig)
    fig,axes=plt.subplots(3,2,figsize=(12,9),layout='constrained',sharex=True,sharey='row')
    for col,route in enumerate(ROUTES):
        cfg=lookup[route,'region']['spec']['config'];target=reference_areas(cfg['mpc']['d_ref'],cfg['mpc']['cam_tilt_deg'])['physical'];fov=np.tan(np.deg2rad([70,45])/2)
        for mode in MODES:
            a=arrays[route,mode];t=np.arange(len(a['drone']))*.1;u=a['inputs'];du=np.diff(np.vstack([np.zeros(4),u]),axis=0)
            axes[0,col].plot(t,np.linalg.norm(a['framing_center_uv']/fov,axis=1),color=COLORS[mode],label=LABELS[mode])
            axes[1,col].plot(t,a['framing_ellipsoid_area']/target,color=COLORS[mode])
            axes[2,col].plot(t[:-1],np.linalg.norm(du[:,:3],axis=1)/.1,color=COLORS[mode])
        axes[0,col].set(title=route.replace('_',' '),ylabel='Center error / FOV scale');axes[0,col].legend(fontsize=8)
        axes[1,col].axhline(1,color='black',ls=':',lw=1);axes[1,col].set(ylabel='Area / common rear target')
        axes[2,col].set(ylabel='Acceleration-command change [m/s³]',xlabel='Physical time [s]')
        for ax in axes[:,col]:ax.set_xlim(0,18);ax.grid(alpha=.2);ax.axvline(4,color='gray',ls=':',lw=.8)
    fig.suptitle('Framing tradeoffs under 200 ms aligned and blocked execution\nFull records, common axes/area reference; dotted4s boundary separates startup from continuation')
    for ext in ['png','pdf']:fig.savefig(root/f'framing.{ext}',dpi=180)
    plt.close(fig);verify(protocol)
    print(json.dumps({k:result[k] for k in ['completed','checks','physical_intervals']}))


if __name__=='__main__':main()
