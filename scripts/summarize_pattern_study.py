"""Saved-state figures and phase-matched shot tracking/framing comparisons."""
import argparse,json,os
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'.cache/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
COLORS=dict(rear='#303e4b',left='#2678ad',right='#b67b29',step='#be513b',smooth='#35805a')


def phase_metrics(a,cfg,end_steps):
    t=np.arange(end_steps+1)*cfg['dt'];u=a['inputs'][:end_steps];ut=t[:-1]
    delta=np.diff(np.vstack([np.zeros(4),u]),axis=0)
    fov=np.tan(np.deg2rad([cfg['mpc']['fov_h_deg'],cfg['mpc']['fov_v_deg']])/2)
    outside=~np.all((a['car_corner_depth'][:end_steps+1]>1e-6)&np.all(np.abs(a['car_corner_uv'][:end_steps+1])<=fov,axis=2),axis=1)
    from drone_following.framing import reference_areas
    area=a['framing_ellipsoid_area'][:end_steps+1];target=reference_areas(cfg['mpc']['d_ref'],cfg['mpc']['cam_tilt_deg'])['physical']
    rms=lambda x:float(np.sqrt(np.mean(np.asarray(x)**2))) if np.size(x) else None
    out={}
    for name,lo,hi in [('full',0,18.00001),('startup',0,4),('preview',4,6),('transition',6,12),('post',12,18.00001)]:
        mask=(t>=lo)&(t<hi);umask=(ut>=lo)&(ut<hi);valid=mask&np.isfinite(area)
        out[name]=dict(samples=int(mask.sum()),input_intervals=int(umask.sum()),
                       bearing_rmse_deg=rms(np.rad2deg(a['pattern_bearing_error_rad'][:end_steps+1][mask])),
                       position_rmse_m=rms(a['pattern_position_error_m'][:end_steps+1][mask]),
                       box_out_pct=float(np.mean(outside[mask])*100) if mask.any() else None,
                       area_relative_error_rms=rms(area[valid]/target-1),
                       acceleration_command_change_rate_rms_mps3=rms(np.linalg.norm(delta[umask,:3],axis=1)/cfg['dt']),
                       yaw_command_change_rate_rms_rad_s2=rms(delta[umask,3]/cfg['dt']))
    return out


def main():
    p=argparse.ArgumentParser();p.add_argument('archive',type=Path);root=p.parse_args().archive
    audit=json.loads((root/'audit.json').read_text());protocol=json.loads((root/'protocol.json').read_text())
    assert audit['recorded']==10 and audit['passed_data_integrity'];arrays={};lookup={};phases=[]
    for row in audit['rows']:
        s=row['spec'];key=(s['route'],s['shot']);lookup[key]=row
        with np.load(root/s['path']/'trajectory.npz') as f:arrays[key]=dict(f)
    for route in ['straight','constant_radius_turn']:
        for names in [['rear','left','right'],['step','smooth']]:
            steps=min(len(arrays[route,n]['inputs']) for n in names)
            phases.append(dict(route=route,group='steady' if len(names)==3 else 'transition',common_duration_s=steps*.1,
                               rows={n:phase_metrics(arrays[route,n],lookup[route,n]['spec']['config'],steps) for n in names}))
    result=dict(planned=10,recorded=10,completed=audit['completed'],checks=audit['checks'],rows=audit['rows'],phase_comparisons=phases,
                scope='Finite task experiment. Steady cases use mode-specific nominal initial poses; post12s metrics separate startup. Both transitions start from identical rear state and have2s known operator-schedule preview; step at6s vs quintic6..12s. Metrics compare each route/group common physical exposure. Common original rear image-area target is never renormalized by shot. No physical-model/delay/weight tuning.')
    (root/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    lines=['# Following-pattern study','',f"{audit['completed']}/10 complete; {audit['checks']:,} audit checks pass.",'',
           '| Route | Shot | Duration [s] | Bearing RMS full/post [deg] | Position RMS full/post [m] | Whole-box FOV loss [%] | Common-target area RMS | Actual min tilt/depth margin [deg/m] |',
           '|---|---|---:|---:|---:|---:|---:|---:|']
    for r in audit['rows']:
        s=r['spec'];m=r['metrics'];q=m['pattern_metrics']['windows'];b=r['actual_margins']
        fmt=lambda v:'—' if v is None else f'{v:.3f}'
        lines.append(f"| {s['route']} | {s['shot']} | {m['evaluated_duration_s']:.1f} | {fmt(q['full']['bearing_rmse_deg'])}/{fmt(q['post']['bearing_rmse_deg'])} | {fmt(q['full']['position_rmse_m'])}/{fmt(q['post']['position_rmse_m'])} | {100*m['car_box_out_of_physical_fov_fraction']:.2f} | {m['framing_area_relative_error_rms_valid_only']:.3f} | {b['actual_roll_pitch_margin_deg']['minimum']:.3f}/{b['actual_center_depth_margin_m']['minimum']:.3f} |")
    lines+=['','Steady initial poses differ by mode; turning starts with car velocity,zero body rate and level look-at, not a perfect turning equilibrium. Post window is12–18s. Area uses the same rear-view physical ellipsoid reference for every shot; it is not a measured silhouette.','',
            '| Route | Shot | Window | Bearing RMS [deg] | Position RMS [m] | Acceleration-command change RMS [m/s³] | Yaw-command change RMS [rad/s²] | FOV loss [%] |',
            '|---|---|---|---:|---:|---:|---:|---:|']
    for group in phases:
        if group['group']!='transition':continue
        for name,windows in group['rows'].items():
            for win in ['preview','transition','post']:
                v=windows[win]
                lines.append(f"| {group['route']} | {name} | {win} | {fmt(v['bearing_rmse_deg'])} | {fmt(v['position_rmse_m'])} | {fmt(v['acceleration_command_change_rate_rms_mps3'])} | {fmt(v['yaw_command_change_rate_rms_rad_s2'])} | {fmt(v['box_out_pct'])} |")
    lines+=['','Input-change statistics use commanded acceleration/yaw rate, not estimated physical jerk. Delta includes the previous actually applied command at window boundaries. Preview means4–6s; transition6–12s. Step feedforward is finite transport, with no differentiated position impulse. Zero prescribed computation delay remains an offline timing assumption.']
    (root/'comparison.md').write_text('\n'.join(lines)+'\n')
    fig,axes=plt.subplots(2,2,figsize=(11,7),layout='constrained')
    for col,route in enumerate(['straight','constant_radius_turn']):
        for row,names in enumerate([['rear','left','right'],['step','smooth']]):
            ax=axes[row,col]
            for name in names:
                a=arrays[route,name];t=np.arange(len(a['drone']))*.1
                ax.plot(t,np.rad2deg(a['pattern_beta_actual_rad']),color=COLORS[name],label=name+' actual')
                ax.plot(t,np.rad2deg(a['pattern_beta_requested_rad']),color=COLORS[name],ls='--',lw=1,label=name+' requested')
            if row==1:
                ax.axvspan(4,6,color='#718096',alpha=.10);ax.axvspan(6,12,color='#d0ae67',alpha=.13)
            ax.set(title=route+(' — steady' if row==0 else ' — transition'),xlabel='Physical time [s]',ylabel='Car-frame bearing β [deg]',xlim=(0,18));ax.grid(alpha=.2);ax.legend(ncol=2,fontsize=8)
    fig.suptitle('Requested vs actual viewpoint from saved MuJoCo states\n0° rear, +30° left, −30° right; dashed=requested; transitions known2s ahead')
    for ext in ['png','pdf']:fig.savefig(root/f'bearing.{ext}',dpi=170)
    plt.close(fig)
    fig,axes=plt.subplots(2,3,figsize=(14,7.5),layout='constrained')
    for row,route in enumerate(['straight','constant_radius_turn']):
        for name in ['rear','left','right','step','smooth']:
            a=arrays[route,name];t=np.arange(len(a['drone']))*.1;r=lookup[route,name];target=r['metrics']['pattern_metrics']['common_area_target']
            axes[row,0].plot(a['drone'][:,0],a['drone'][:,1],color=COLORS[name],label=name)
            axes[row,1].plot(t,a['framing_ellipsoid_area']/target,color=COLORS[name],label=name)
            fov=np.tan(np.deg2rad([70,45])/2);margin=1-np.max(np.abs(a['car_corner_uv'])/fov,axis=(1,2))
            axes[row,2].plot(t,margin,color=COLORS[name],label=name)
        car=arrays[route,'rear']['car'];axes[row,0].plot(car[:,0],car[:,1],'k--',label='car');axes[row,0].axis('equal')
        axes[row,0].set(title=route+' — realized paths',xlabel='World x [m]',ylabel='World y [m]')
        axes[row,1].axhline(1,color='black',ls=':',lw=1);axes[row,1].set(title='Same rear-view area target',xlabel='Time [s]',ylabel='Actual ellipsoid area / common target')
        axes[row,2].axhline(0,color='black',ls=':',lw=1);axes[row,2].set(title='Actual rigid-camera corner margin',xlabel='Time [s]',ylabel='1 − max normalized |corner uv|')
        for ax in axes[row]:ax.grid(alpha=.2);ax.legend(ncol=3,fontsize=7)
    fig.suptitle('Shot geometry and actual framing — same plant, camera, weights and image-size target')
    for ext in ['png','pdf']:fig.savefig(root/f'framing.{ext}',dpi=170)
    plt.close(fig)
    print(json.dumps({k:result[k] for k in ['recorded','completed','checks']}))


if __name__=='__main__':main()
