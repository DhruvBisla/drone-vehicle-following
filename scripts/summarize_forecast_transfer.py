"""Matched-duration transfer metrics and figures from saved trajectories."""
import argparse,json,os
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'.cache/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from drone_following.framing import reference_areas
ROUTES=['smooth_lane_change','speed_weave'];MODES=['current_cv','causal_ctrv']
COLORS=dict(current_cv='#bb593e',causal_ctrv='#208574')
LABELS=dict(current_cv='Current CV',causal_ctrv='Causal CTRV')


def windows(a,cfg,end):
    t=np.arange(end+1)*cfg['dt'];ut=t[:-1];u=a['inputs'][:end]
    du=np.diff(np.vstack([np.zeros(4),u]),axis=0)
    fov=np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'],cfg['mpc']['fov_v_deg']])/2)
    outside=~np.all((a['car_corner_depth'][:end+1]>1e-6)&np.all(np.abs(a['car_corner_uv'][:end+1])<=fov,axis=2),axis=1)
    area=a['framing_ellipsoid_area'][:end+1];target=reference_areas(cfg['mpc']['d_ref'],cfg['mpc']['cam_tilt_deg'])['physical']
    rms=lambda x:float(np.sqrt(np.mean(np.asarray(x)**2))) if np.size(x) else None
    result={}
    for name,lo,hi in [('full',0,np.inf),('startup',0,4),('continuation',4,np.inf)]:
        mask=(t>=lo)&(t<hi);umask=(ut>=lo)&(ut<hi);valid=mask&np.isfinite(area)
        result[name]=dict(samples=int(mask.sum()),input_intervals=int(umask.sum()),
                          bearing_rmse_deg=rms(np.rad2deg(a['pattern_bearing_error_rad'][:end+1][mask])),
                          position_rmse_m=rms(a['pattern_position_error_m'][:end+1][mask]),
                          fov_loss_pct=float(100*np.mean(outside[mask])) if mask.any() else None,
                          common_area_relative_error_rms=rms(area[valid]/target-1),
                          acceleration_command_change_rms_mps3=rms(np.linalg.norm(du[umask,:3],axis=1)/cfg['dt']),
                          yaw_command_change_rms_rad_s2=rms(du[umask,3]/cfg['dt']))
    return result


def main():
    p=argparse.ArgumentParser();p.add_argument('archive',type=Path);root=p.parse_args().archive.resolve()
    audit=json.loads((root/'audit.json').read_text());protocol=json.loads((root/'protocol.json').read_text());offline=json.loads((root/'offline-checks.json').read_text())
    assert audit['recorded']==4 and audit['passed_data_integrity']
    arrays={};lookup={};rows=[];pairs=[]
    for r in audit['rows']:
        s=r['spec'];key=(s['route'],s['mode']);lookup[key]=r
        with np.load(root/s['path']/'trajectory.npz') as f:arrays[key]=dict(f)
        m=r['metrics']
        rows.append(dict(route=s['route'],mode=s['mode'],completed=m['completed'],duration_s=m['evaluated_duration_s'],
                         full_observed_windows=windows(arrays[key],s['config'],m['executed_steps']),actual_margins=r['actual_margins'],
                         solve_ms_median=m['solve_ms_median'],solve_ms_p95=m['solve_ms_p95'],solve_ms_max=m['solve_ms_max'],nominal100ms_exceedance_fraction=m['solve_deadline_exceedance_fraction'],
                         image_center_rms=m['framing_center_image_rms_fov_normalized'],outer_region_outside_fraction=m['framing_outer_region_outside_fraction'],outer_region_max_violation_m=m['framing_outer_region_max_violation_m'],
                         accepted_prefix_forecast_audit=r['forecast_audit'],rejected_decisions=r['rejected_decisions']))
    for route in ROUTES:
        end=min(len(arrays[route,mode]['inputs']) for mode in MODES)
        pairs.append(dict(route=route,common_duration_s=end*.1,windows={mode:windows(arrays[route,mode],lookup[route,mode]['spec']['config'],end) for mode in MODES}))
    result=dict(planned=4,recorded=4,completed=audit['completed'],checks=audit['checks'],rows=rows,common_prefix_pairs=pairs,
                effective_forecast_settings=protocol['effective_forecast_settings'],offline_forecast=offline,
                scope='Two previously used routes varying both speed and curvature; new matched rear-shot forecast comparison. Full/startup0–4/continuation4–18, continuation is not steady state. Pair metrics use shared exposure; physical margins use full observed coverage. No additional tuning or oracle.')
    (root/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    fmt=lambda x:'—' if x is None else f'{x:.4f}'
    lines=['# Forecast transfer on varying routes','',f"{audit['completed']}/4 complete; {audit['checks']:,} independent checks pass.",'',
           '| Route | Forecast | Observed duration [s] | Bearing RMS full/startup/continuation [deg] | Position RMS full [m] | FOV loss [%] | Area RMS | Min actual tilt/depth margin [deg/m] |',
           '|---|---|---:|---:|---:|---:|---:|---:|']
    for r in rows:
        w=r['full_observed_windows'];b=r['actual_margins']
        lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {r['duration_s']:.1f} | {'/'.join(fmt(w[x]['bearing_rmse_deg']) for x in ['full','startup','continuation'])} | {fmt(w['full']['position_rmse_m'])} | {fmt(w['full']['fov_loss_pct'])} | {fmt(w['full']['common_area_relative_error_rms'])} | {b['actual_roll_pitch_margin_deg']['minimum']:.3f}/{b['actual_center_depth_margin_m']['minimum']:.3f} |")
    lines+=['','Startup includes0<=t<4; continuation includes4<=t<=observed end, not steady state. Whole-camera metrics use100ms samples. Actual margins use full observed2ms replay, potentially unequal exposure if a run fails. No zero-error/safety claim follows from completion.','',
            '| Route | Shared duration [s] | Forecast | Window | Bearing RMS [deg] | Position RMS [m] | FOV loss [%] | Area RMS | Acceleration-command change RMS [m/s³] |',
            '|---|---:|---|---|---:|---:|---:|---:|---:|']
    for pair in pairs:
        for mode in MODES:
            for name,w in pair['windows'][mode].items():
                lines.append(f"| {pair['route']} | {pair['common_duration_s']:.1f} | {LABELS[mode]} | {name} | {fmt(w['bearing_rmse_deg'])} | {fmt(w['position_rmse_m'])} | {fmt(w['fov_loss_pct'])} | {fmt(w['common_area_relative_error_rms'])} | {fmt(w['acceleration_command_change_rms_mps3'])} |")
    lines+=['','Input variation is command difference per100ms, not physical jerk. The first delta is relative to initial hover. The common rear ellipsoid-area target is unchanged.','',
            '| Route | Forecast | Offline full car2s endpoint RMS [m] | Offline full shot2s endpoint RMS [m] | Used yaw-rate RMS error [rad/s] |',
            '|---|---|---:|---:|---:|']
    for route in ROUTES:
        for mode in MODES:
            w=offline['routes'][route]['forecast'][mode]['windows']['full']
            lines.append(f"| {route} | {LABELS[mode]} | {w['car_endpoint_rmse_m']:.4f} | {w['shot_endpoint_rmse_m']:.4f} | {w['used_rate_rmse_rad_s']:.5f} |")
    lines+=['','Offline forecast diagnostics cover all180 submissions independently of closed-loop success. Future truth/analytic derivatives are evaluation-only; neither controller receives them. CV may log a source yaw-rate estimate but does not use it. Both speed and curvature change, so this is a finite transfer check, not pure-curvature isolation or a held-out-route claim.','',
            '| Route | Forecast | Solve median/p95/max [ms] | Nominal100ms exceedance [%] | Soft outer departure [%] |',
            '|---|---|---:|---:|---:|']
    for r in rows:lines.append(f"| {r['route']} | {LABELS[r['mode']]} | {r['solve_ms_median']:.1f}/{r['solve_ms_p95']:.1f}/{r['solve_ms_max']:.1f} | {100*r['nominal100ms_exceedance_fraction']:.1f} | {100*r['outer_region_outside_fraction']:.2f} |")
    lines+=['','All four solves were run as concurrent offline jobs. Walltime includes machine contention and excludes wrapper overhead; it does not demonstrate real-time operation. Effective communication is delay0/drop0/pub1; prescribed computation latency0. Retained original cfg communication/info fields are overridden by the injected channels.']
    (root/'comparison.md').write_text('\n'.join(lines)+'\n')
    fig,axes=plt.subplots(3,2,figsize=(12,9),layout='constrained')
    for col,route in enumerate(ROUTES):
        off=offline['routes'][route];tt=np.array(off['forecast']['current_cv']['time_s'])
        for mode in MODES:
            a=arrays[route,mode];t=np.arange(len(a['drone']))*.1
            axes[0,col].plot(t,np.rad2deg(a['pattern_bearing_error_rad']),color=COLORS[mode],label=LABELS[mode])
            axes[1,col].plot(t,a['pattern_position_error_m'],color=COLORS[mode])
            axes[2,col].plot(tt,off['forecast'][mode]['used_rate_rad_s'],color=COLORS[mode],label=LABELS[mode]+' used')
        axes[0,col].axhline(0,color='black',ls=':',lw=1);axes[0,col].set(title=route.replace('_',' '),ylabel='Signed bearing error [deg]');axes[0,col].legend(fontsize=8)
        axes[1,col].set(ylabel='Requested-position error [m]')
        axes[2,col].plot(tt,off['true_yaw_rate_rad_s'],'k--',lw=1,label='True rate (evaluation)');axes[2,col].set(ylabel='Car yaw rate [rad/s]');axes[2,col].legend(fontsize=8)
        for ax in axes[:,col]:ax.set(xlabel='Physical time [s]',xlim=(0,18));ax.grid(alpha=.2);ax.axvline(4,color='gray',ls=':',lw=1)
    fig.suptitle('Rear-shot forecast transfer — frozen controller, varying speed and curvature\nTop/middle: saved closed-loop states; bottom: pre-run exogenous forecast diagnostic')
    for ext in ['png','pdf']:fig.savefig(root/f'tracking.{ext}',dpi=170)
    plt.close(fig)
    fig,axes=plt.subplots(3,2,figsize=(12,9),layout='constrained')
    for col,route in enumerate(ROUTES):
        for mode in MODES:
            a=arrays[route,mode];t=np.arange(len(a['drone']))*.1;cfg=lookup[route,mode]['spec']['config'];target=lookup[route,mode]['metrics']['pattern_metrics']['common_area_target']
            fov=np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'],cfg['mpc']['fov_v_deg']])/2);margin=1-np.max(np.abs(a['car_corner_uv'])/fov,axis=(1,2))
            axes[0,col].plot(t,a['framing_ellipsoid_area']/target,color=COLORS[mode],label=LABELS[mode]);axes[1,col].plot(t,margin,color=COLORS[mode])
            f=offline['routes'][route]['forecast'][mode];axes[2,col].plot(f['time_s'],f['shot_endpoint_error_m'],color=COLORS[mode])
        axes[0,col].axhline(1,color='black',ls=':',lw=1);axes[0,col].set(title=route.replace('_',' '),ylabel='Area / common rear target');axes[0,col].legend(fontsize=8)
        axes[1,col].axhline(0,color='black',ls=':',lw=1);axes[1,col].set(ylabel='Normalized whole-box FOV margin')
        axes[2,col].set(ylabel='Shot2s endpoint error [m]')
        for ax in axes[:,col]:ax.set(xlabel='Physical time [s]',xlim=(0,18));ax.grid(alpha=.2);ax.axvline(4,color='gray',ls=':',lw=1)
    fig.suptitle('Framing tradeoffs and forecast error\nCamera from saved states; bottom diagnostic evaluated over all180 submissions before running control')
    for ext in ['png','pdf']:fig.savefig(root/f'framing.{ext}',dpi=170)
    plt.close(fig)
    print(json.dumps({k:result[k] for k in ['recorded','completed','checks']}))


if __name__=='__main__':main()
