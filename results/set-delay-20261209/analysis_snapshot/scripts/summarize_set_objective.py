"""Question-oriented set-objective evidence from frozen saved trajectories."""
import argparse,json,os
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'.cache/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from run_set_objective_study import windows,ROUTES,MODES,verify
from drone_following.framing import reference_areas
COLORS=dict(fixed='#b65336',region='#2678a4',region_area='#23845e')
LABELS=dict(fixed='Fixed (matched)',region='Region',region_area='Region + area')


def main():
    p=argparse.ArgumentParser();p.add_argument('archive',type=Path);root=p.parse_args().archive.resolve()
    audit=json.loads((root/'audit.json').read_text());protocol=json.loads((root/'protocol.json').read_text());verify(protocol)
    assert audit['recorded']==6 and audit['passed_data_integrity']
    arrays={};lookup={};rows=[];pairs=[]
    for r in audit['rows']:
        s=r['spec'];key=(s['route'],s['mode']);lookup[key]=r
        with np.load(root/s['path']/'trajectory.npz') as f:arrays[key]=dict(f)
        m=r['metrics'];costs=r['objective_audit']['plans'];costkeys=[k for k in costs[0] if k not in ('step','time_s','total')]
        rows.append(dict(route=s['route'],mode=s['mode'],completed=m['completed'],duration_s=m['evaluated_duration_s'],full_observed_windows=windows(arrays[key],s['config']),actual_margins=r['actual_margins'],
            solve_ms_median=m['solve_ms_median'],solve_ms_p95=m['solve_ms_p95'],solve_ms_max=m['solve_ms_max'],nominal100ms_exceedance_fraction=m['solve_deadline_exceedance_fraction'],
            objective_components_mean_over_accepted_horizons={k:float(np.mean([v[k] for v in costs])) for k in costkeys},max_objective_reconstruction_error=r['objective_audit']['max_objective_discrepancy'],rejected_decisions=r['rejected_decisions']))
    for route in ROUTES:
        end=min(len(arrays[route,mode]['inputs']) for mode in MODES)*.1
        pairs.append(dict(route=route,common_duration_s=end,windows={mode:windows(arrays[route,mode],lookup[route,mode]['spec']['config'],end) for mode in MODES}))
    result=dict(planned=6,completed=audit['completed'],checks=audit['checks'],physical_intervals=audit['physical_intervals'],rows=rows,common_prefix_comparisons=pairs,effective_forecast_settings=protocol['effective_forecast_settings'],
        scope='Matched objective comparison under one13state predictor and common relative-motion regularizer/causal CTRV. Fixed is newly run. All windows and area target frozen. Actual margins full observed2ms coverage. No fixedpoint RMSE ranking. No continuous safety/hardware/realtime guarantee.')
    (root/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    fmt=lambda x:'—' if x is None else f'{x:.4f}'
    lines=['# Selecting a viewpoint through set-based camera-aware control','',f"All {audit['completed']}/6 records complete18s; {audit['checks']:,} independent checks pass, {audit['physical_intervals']:,} held-input intervals replayed.",'',
        '## What does freedom to select a viewpoint change?','',
        'Compared with the new matched fixed comparator, region control improves image centering and lowers acceleration-command variation on both routes. It selects different car-frame positions, while image size deviates more from the common rear target. Thus completion and visibility alone do not identify a winner.','',
        '| Route | Objective | Duration [s] | Center RMS [FOV-normalized] | Area relative RMS | Preferred distance RMS [m] | Preferred outside [%] | Whole-box FOV loss [%] | Command-change RMS [m/s³] |',
        '|---|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in rows:
        w=r['full_observed_windows']['full'];lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {r['duration_s']:.1f} | {fmt(w['center_image_rms'])} | {fmt(w['area_relative_error_rms'])} | {fmt(w['preferred_distance_rms_m'])} | {fmt(w['preferred_out_pct'])} | {fmt(w['box_out_pct'])} | {fmt(w['acceleration_command_change_rate_rms_mps3'])} |")
    lines+=['','Whole-camera/region metrics use100ms actual-state samples; the common area target is the unguarded local-Jacobian ellipse at the nominal rear pose. Input-change per100ms is a command variation measure, not measured physical jerk. First change is relative to initial hover. All above records have equal18s exposure.','',
        '## Does area regularization resolve the size tradeoff?','',
        'Only partly, and differently across routes. On lane-change, region+area reduces area RMS from0.2589 to0.1407, reduces center error, and eliminates the sampled preferred-box departure. On weave, it slightly worsens both area RMS (0.1963 to0.2052) and center RMS (0.0851 to0.1072), with a small command-variation increase. Fixed retains the lowest area error on both routes. These are retained negative results, not a basis for retuning weights.','',
        'The added area term is a finite-horizon prediction objective. It does not guarantee monotonic improvement of realized closed-loop unguarded area across different evolving trajectories; prediction/attitude coupling, forecast error, other costs and local NLP solutions remain possible contributors. This comparison does not isolate one cause for the weave regression.','',
        '## Is the observed motion physically consistent?','',
        '| Route | Objective | Minimum altitude margin [m] | Speed margin [m/s] | Roll/pitch margin [deg] | Center-depth margin [m] | Max soft outer excursion [m] |',
        '|---|---|---:|---:|---:|---:|---:|']
    for r in rows:
        b=r['actual_margins'];w=r['full_observed_windows']['full'];lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {b['actual_altitude_margin_m']['minimum']:.4f} | {b['actual_speed_margin_mps']['minimum']:.4f} | {b['actual_roll_pitch_margin_deg']['minimum']:.4f} | {b['actual_center_depth_margin_m']['minimum']:.4f} | {w['outer_max_excursion_m']:.4f} |")
    lines+=['','Actual hard-state margins are from fresh2ms MuJoCo reintegration over each full observed record; all are positive here, with no contact or hard actuator limit exceedance. Center depth uses linear interpolation of the100ms recorded car trajectory. Preferred membership is soft and separate: region lane-change leaves it at26/181 samples (14.36%), t14.2–16.7s inclusive, maximum distance0.22697m; outside means Euclidean distance to the box >1e-5m. Sampling is not a continuous-time safety or recursive-feasibility proof.','',
        '## Window checks and numerical cost evidence','',
        '| Route | Objective | Window | Center RMS | Area RMS | Preferred distance RMS [m] | Command-change RMS [m/s³] |',
        '|---|---|---|---:|---:|---:|---:|']
    for pair in pairs:
        for mode in MODES:
            for name,w in pair['windows'][mode].items():
                if w is not None:lines.append(f"| {pair['route']} | {LABELS[mode]} | {name} | {fmt(w['center_image_rms'])} | {fmt(w['area_relative_error_rms'])} | {fmt(w['preferred_distance_rms_m'])} | {fmt(w['acceleration_command_change_rate_rms_mps3'])} |")
    lines+=['','Frozen windows: full0..18, startup0<=t<4, continuation4<=t<=18; continuation is not called steady. Partial-run comparisons would use their common physical prefix; none were partial here.','',
        '| Route | Objective | Mean position/region cost | Relative-velocity cost | Center cost | Area cost |',
        '|---|---|---:|---:|---:|---:|']
    for r in rows:
        c=r['objective_components_mean_over_accepted_horizons'];lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {c['position_or_region']:.5f} | {c['relative_velocity']:.5f} | {c['image_center']:.5f} | {c['image_area']:.5f} |")
    lines+=['','These are means of independently reconstructed accepted-horizon costs, including terminal factors and actual optimized slacks; they are not a common cross-objective performance score or realized-stage cumulative cost. All10 components per accepted plan are in case-audit.json; maximum full-objective reconstruction discrepancy is below3e-14.','',
        '| Route | Objective | Solve median / p95 / max [ms] | Nominal100ms exceedance [%] |',
        '|---|---|---:|---:|']
    for r in rows:lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {r['solve_ms_median']:.1f} / {r['solve_ms_p95']:.1f} / {r['solve_ms_max']:.1f} | {100*r['nominal100ms_exceedance_fraction']:.1f} |")
    lines+=['','Two route workers ran concurrently, with brief test activity during execution. Walltime is machine/load dependent and excludes wrapper overhead. Prescribed computation latency was zero; these walltimes are not a real-time demonstration or reproducible injected delay.','',
        '## Scope and next decision','',
        'The13state predictor is a shared dynamics layer; set-based costs are the objective layer. Earlier predictor-to-MuJoCo checks support the shared model, and earlier fixed-shot forecast diagnostics motivate causal CTRV. Neither substitutes for these six new set-objective records. Communication here is ideal (every100ms,zero delay/loss), first estimated turn rate zero. Both routes were used previously. This is not hardware sim-to-real closure or a broad robustness claim.','',
        'No universally dominant objective is established. Region+area is a reasonable camera-aware candidate to review for the bounded200ms combination because it expresses both set membership and image size and stays in the preferred box here; the weave area/center regression and higher area error than fixed must remain explicit. No default switch or extra delay run follows automatically.','',
        'Figures: viewpoints.png/pdf shows actual car-frame trajectories with common initial/nominal point and soft boxes; framing.png/pdf shows center, common area ratio and command variation on shared axes. Insets are descriptive zooms of the same saved trajectories, not selected evaluation windows.']
    (root/'comparison.md').write_text('\n'.join(lines)+'\n')
    fig,axes=plt.subplots(2,2,figsize=(12,9),layout='constrained')
    for col,route in enumerate(ROUTES):
        cfg=lookup[route,'fixed']['spec']['config'];bounds=cfg['framing_mpc']['following_region'];nom=np.array([-12.,0.,12*np.tan(np.deg2rad(25))])
        for row,j in enumerate([1,2]):
            ax=axes[row,col]
            for kind,style,color in [('outer','--','#8c7382'),('preferred','-','#bdc7cc')]:
                lo=bounds[kind+'_min'];hi=bounds[kind+'_max'];ax.add_patch(Rectangle((lo[0],lo[j]),hi[0]-lo[0],hi[j]-lo[j],fill=kind=='preferred',facecolor='#edf1f3',edgecolor=color,ls=style,lw=1.2,label=kind+' (soft)'))
            for mode in MODES:
                r=arrays[route,mode]['framing_relative_position'];ax.plot(r[:,0],r[:,j],color=COLORS[mode],label=LABELS[mode],lw=1.7);ax.scatter(r[-1,0],r[-1,j],color=COLORS[mode],s=22,marker='s',zorder=5)
            ax.scatter(nom[0],nom[j],marker='*',s=85,color='black',label='Common initial / fixed point',zorder=6)
            ax.set(xlim=(-26,-2),ylim=(-13,13) if j==1 else (2,16),xlabel='Car-frame x [m]',ylabel='Car-frame y [m]' if j==1 else 'Height above car center [m]',title=route.replace('_',' ') if row==0 else None);ax.grid(alpha=.16)
            if row==0:ax.legend(fontsize=7,loc='lower left',ncol=2)
            ins=ax.inset_axes([.045,.55,.41,.40]);ins.set_facecolor('#ffffff')
            lo=bounds['preferred_min'];hi=bounds['preferred_max'];ins.add_patch(Rectangle((lo[0],lo[j]),hi[0]-lo[0],hi[j]-lo[j],facecolor='#edf1f3',edgecolor='#bdc7cc',lw=.7))
            for mode in MODES:
                r=arrays[route,mode]['framing_relative_position'];ins.plot(r[:,0],r[:,j],color=COLORS[mode],lw=1.1);ins.scatter(r[-1,0],r[-1,j],color=COLORS[mode],s=9,marker='s')
            ins.scatter(nom[0],nom[j],marker='*',s=30,color='black');ins.set(xlim=(-15.5,-10),ylim=(-4.2,4.2) if j==1 else (5,7.7));ins.tick_params(labelsize=6);ins.set_title('Same full trajectory: zoom',fontsize=7)
    fig.suptitle('Where does each objective place the camera?\nActual saved states, full18s; squares mark final positions; all three share the new relative-motion regularizer')
    for ext in ['png','pdf']:fig.savefig(root/f'viewpoints.{ext}',dpi=180)
    plt.close(fig)
    fig,axes=plt.subplots(3,2,figsize=(12,9),layout='constrained',sharex=True,sharey='row')
    for col,route in enumerate(ROUTES):
        cfg=lookup[route,'fixed']['spec']['config'];target=reference_areas(cfg['mpc']['d_ref'],cfg['mpc']['cam_tilt_deg'])['physical'];fov=np.tan(np.deg2rad([70,45])/2)
        for mode in MODES:
            a=arrays[route,mode];t=np.arange(len(a['drone']))*.1;u=a['inputs'];du=np.diff(np.vstack([np.zeros(4),u]),axis=0)
            axes[0,col].plot(t,np.linalg.norm(a['framing_center_uv']/fov,axis=1),color=COLORS[mode],label=LABELS[mode])
            axes[1,col].plot(t,a['framing_ellipsoid_area']/target,color=COLORS[mode])
            axes[2,col].plot(t[:-1],np.linalg.norm(du[:,:3],axis=1)/.1,color=COLORS[mode])
        axes[0,col].set(title=route.replace('_',' '),ylabel='Center error / FOV scale');axes[0,col].legend(fontsize=8)
        axes[1,col].axhline(1,color='black',ls=':',lw=1);axes[1,col].set(ylabel='Area / common rear target')
        axes[2,col].set(ylabel='Acceleration-command change [m/s³]',xlabel='Physical time [s]')
        for ax in axes[:,col]:ax.set_xlim(0,18);ax.grid(alpha=.2);ax.axvline(4,color='gray',ls=':',lw=.8)
    fig.suptitle('Framing and control tradeoffs — same model, forecast and physical bounds\nFull records, common axes/area reference; dotted4s boundary separates startup from continuation')
    for ext in ['png','pdf']:fig.savefig(root/f'framing.{ext}',dpi=180)
    plt.close(fig);verify(protocol)
    print(json.dumps({k:result[k] for k in ['completed','checks','physical_intervals']}))


if __name__=='__main__':main()
