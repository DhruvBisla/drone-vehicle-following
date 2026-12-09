"""Matched forecast comparison from frozen saved states and independent audits."""
import argparse, json, os
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR', str(ROOT / '.cache/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

MODES = ['current_cv', 'oracle', 'causal_ctrv']
LABELS = dict(current_cv='Current CV', oracle='Oracle (noncausal)', causal_ctrv='Causal CTRV')
COLORS = dict(current_cv='#bb593e', oracle='#7d6baa', causal_ctrv='#208574')


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('archive', type=Path)
    root = parser.parse_args().archive.resolve()
    protocol = json.loads((root / 'protocol.json').read_text())
    audit = json.loads((root / 'audit.json').read_text())
    assert audit['recorded'] == 6 and audit['passed_data_integrity']
    oldroot = ROOT / protocol['baseline_archive']
    oldaudit = json.loads((oldroot / 'audit.json').read_text())
    arrays, rows = {}, []
    for shot in ['rear', 'left', 'right']:
        baseline = next(r for r in oldaudit['rows'] if r['spec']['route'] == 'constant_radius_turn' and r['spec']['shot'] == shot)
        for mode in MODES:
            if mode == 'current_cv':
                r = baseline; directory = oldroot / r['spec']['path']
            else:
                r = next(r for r in audit['rows'] if r['spec']['mode'] == mode and r['spec']['shot'] == shot)
                directory = root / r['spec']['path']
            with np.load(directory / 'trajectory.npz') as f: a = dict(f)
            arrays[shot, mode] = a
            errors = np.linalg.norm(a['car_predictions'][:, :, :3] - a['future_car_truth'][:, :, :3], axis=2)
            m = r['metrics']; w = m['pattern_metrics']['windows']; b = r['actual_margins']
            row = dict(shot=shot, mode=mode, path=str(directory.relative_to(ROOT)), completed=m['completed'], duration_s=m['evaluated_duration_s'],
                       post_bearing_rmse_deg=w['post']['bearing_rmse_deg'], full_bearing_rmse_deg=w['full']['bearing_rmse_deg'],
                       startup_0_to_4s_bearing_rmse_deg=float(np.sqrt(np.mean(np.rad2deg(a['pattern_bearing_error_rad'][:40])**2))),
                       post_position_rmse_m=w['post']['position_rmse_m'],
                       post_bearing_reduction_pct=100*(1-w['post']['bearing_rmse_deg']/baseline['metrics']['pattern_metrics']['windows']['post']['bearing_rmse_deg']),
                       whole_box_fov_loss_pct=100*m['car_box_out_of_physical_fov_fraction'], area_relative_error_rms=m['framing_area_relative_error_rms_valid_only'],
                       center_image_rms=m['framing_center_image_rms_fov_normalized'], outer_region_outside_fraction=m['framing_outer_region_outside_fraction'],
                       tilt_margin_deg=b['actual_roll_pitch_margin_deg']['minimum'], depth_margin_m=b['actual_center_depth_margin_m']['minimum'],
                       actual_margins=b, car_endpoint_error_rms_m=float(np.sqrt(np.mean(errors[:, -1]**2))),
                       car_endpoint_error_after_bootstrap_rms_m=float(np.sqrt(np.mean(errors[1:, -1]**2))),
                       solve_ms_median=m['solve_ms_median'], solve_ms_p95=m['solve_ms_p95'], solve_ms_max=m['solve_ms_max'],
                       nominal_100ms_exceedance_fraction=m['solve_deadline_exceedance_fraction'])
            rows.append(row)
    effective = dict(current_cv=dict(publish_every_steps=1, delay_steps=0, drop_probability=0, state_age_s=0, forecast='Current position and velocity, frozen heading'),
                     oracle=dict(forecast='Exact future route; noncausal diagnostic only', state_age_s=0),
                     causal_ctrv=dict(publish_every_steps=1, delay_steps=0, drop_probability=0, state_age_s=0, bootstrap_yaw_rate_rad_s=0,
                                      forecast='Wrapped heading difference from current and previous received observations; coherent constant-turn p/v/yaw'))
    result = dict(new_records=6, baseline_records_reused=3, completed=audit['completed'], checks=audit['checks'], rows=rows,
                  effective_forecast_settings=effective,
                  scope='Same constant-radius route, steady shots, plant, objective, weights, bounds and initial states. All records18s; post12–18s. Zero prescribed computation delay. CTRV matches this route assumption; no varying-curvature/noise/delay robustness claim. Original config communication/info fields are overridden by injected forecast channels.')
    (root / 'comparison.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    lines = ['# Turning forecast diagnosis', '', 'Six new18s records; three frozen current-CV records reused. Post window12–18s. No weights or physical parameters changed.', '',
             '| Shot | Forecast | Post bearing RMS [deg] | Post position RMS [m] | Bearing reduction vs CV [%] | FOV loss [%] | Area RMS | Min tilt/depth margin [deg/m] | Solve median/p95 [ms] |',
             '|---|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in rows:
        lines.append(f"| {r['shot']} | {LABELS[r['mode']]} | {r['post_bearing_rmse_deg']:.4f} | {r['post_position_rmse_m']:.4f} | {r['post_bearing_reduction_pct']:.2f} | {r['whole_box_fov_loss_pct']:.2f} | {r['area_relative_error_rms']:.4f} | {r['tilt_margin_deg']:.3f}/{r['depth_margin_m']:.3f} | {r['solve_ms_median']:.1f}/{r['solve_ms_p95']:.1f} |")
    lines += ['', 'FOV/area and margins cover the full18s, including initialization. Physical bounds are independently replayed every2ms; FOV and area use saved100ms camera samples and the unchanged common rear ellipsoid-area target. These are sampled diagnostics, not continuous safety or real-time guarantees.', '',
              '| Forecast | Car2s endpoint RMS [m] | Excluding first zero-rate bootstrap [m] |', '|---|---:|---:|']
    for r in rows[:3]:
        lines.append(f"| {LABELS[r['mode']]} | {r['car_endpoint_error_rms_m']:.8g} | {r['car_endpoint_error_after_bootstrap_rms_m']:.8g} |")
    lines += ['', 'Vehicle forecasts are identical across shots. The first causal forecast is CV because no previous heading has arrived. All subsequent estimates use received history only; the exact constant-turn route is favorable to CTRV.', '',
              'Effective settings: CV and CTRV publish and receive every100ms, with zero loss, communication delay and computation delay. Oracle reads true future only as a diagnostic. The original config fields retained in protocol/summary are baseline provenance and are overridden by the injected channel; they do not indicate a delay/drop experiment.', '',
              'Runtime is desktop solver walltime, including solver contention during parallel records. Nominal100ms exceedance is not a measured deployment deadline result; wrapper/propagation overhead is not included.']
    lines += ['', '| Shot | Forecast | Full bearing RMS [deg] | Startup0–4s bearing RMS [deg] |', '|---|---|---:|---:|']
    for r in rows:
        lines.append(f"| {r['shot']} | {LABELS[r['mode']]} | {r['full_bearing_rmse_deg']:.4f} | {r['startup_0_to_4s_bearing_rmse_deg']:.4f} |")
    (root / 'comparison.md').write_text('\n'.join(lines)+'\n')
    fig, axes = plt.subplots(2, 3, figsize=(12, 6.6), layout='constrained')
    for col, shot in enumerate(['rear', 'left', 'right']):
        for mode in MODES:
            a = arrays[shot, mode]; t = np.arange(len(a['drone']))*.1
            axes[0,col].plot(t, np.rad2deg(a['pattern_beta_actual_rad']), color=COLORS[mode], label=LABELS[mode], ls='--' if mode=='oracle' else '-')
            axes[1,col].plot(t, np.rad2deg(a['pattern_bearing_error_rad']), color=COLORS[mode], label=LABELS[mode], ls='--' if mode=='oracle' else '-')
        axes[0,col].plot(t, np.rad2deg(a['pattern_beta_requested_rad']), 'k:', label='Requested')
        axes[0,col].set(title=shot.capitalize(), ylabel='Actual bearing [deg]')
        axes[1,col].axhline(0, color='black', ls=':', lw=1)
        axes[1,col].set(ylim=(-1,1), ylabel='Signed error [deg] — zoom')
        for ax in axes[:,col]:
            ax.set(xlabel='Physical time [s]', xlim=(0,18)); ax.grid(alpha=.2); ax.axvspan(12,18,color='#7b8794',alpha=.08)
        axes[0,col].legend(fontsize=7)
    fig.suptitle('Turning viewpoint: forecast-only comparison from saved MuJoCo states\nLower row zoom clips the large CV bias and startup; shaded window12–18s')
    for ext in ['png','pdf']: fig.savefig(root/f'bearing.{ext}', dpi=170)
    plt.close(fig)
    fig, axes = plt.subplots(2,3,figsize=(12,6.6),layout='constrained')
    for col,shot in enumerate(['rear','left','right']):
        for mode in MODES:
            a=arrays[shot,mode];t=np.arange(len(a['drone']))*.1
            target=next(r for r in audit['rows'] if r['spec']['shot']==shot)['metrics']['pattern_metrics']['common_area_target']
            margin=1-np.max(np.abs(a['car_corner_uv'])/np.tan(np.deg2rad([70,45])/2),axis=(1,2))
            axes[0,col].plot(t,a['framing_ellipsoid_area']/target,color=COLORS[mode],label=LABELS[mode],ls='--' if mode=='oracle' else '-')
            axes[1,col].plot(t,margin,color=COLORS[mode],ls='--' if mode=='oracle' else '-')
        axes[0,col].axhline(1,color='black',ls=':',lw=1);axes[0,col].set(title=shot.capitalize(),ylabel='Area / common rear target');axes[0,col].legend(fontsize=7)
        axes[1,col].axhline(0,color='black',ls=':',lw=1);axes[1,col].set(ylabel='Normalized whole-box FOV margin')
        for ax in axes[:,col]:ax.set(xlabel='Physical time [s]',xlim=(0,18));ax.grid(alpha=.2)
    fig.suptitle('Actual camera tradeoffs — fixed camera and common image-area target\nPositive FOV margin means all projected corners are inside; depth checked separately')
    for ext in ['png','pdf']:fig.savefig(root/f'framing.{ext}',dpi=170)
    plt.close(fig)
    print(json.dumps({k:result[k] for k in ['new_records','completed','checks']}))


if __name__ == '__main__': main()
