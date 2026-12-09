"""Require all prospective records, audit them and report actual physical margins."""
import argparse
import hashlib
import itertools
import json
from pathlib import Path
import sys
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
import audit_framing_results as audit
from audit_actual_margins import replay_margins
from summarize_outer_feasibility import prefix_metrics


def main():
    p = argparse.ArgumentParser(description=__doc__); p.add_argument('archive', type=Path); args = p.parse_args()
    root = args.archive; protocol = json.loads((root/'protocol.json').read_text())
    for f, h in protocol['source_sha256'].items():
        assert hashlib.sha256((ROOT/f).read_bytes()).hexdigest() == h, f
    groups, rows, prefixes = [], [], []
    for group in protocol['groups']:
        directory = root/group['path']; manifest = json.loads((directory/'summary.json').read_text())
        assert manifest['config'] == group['config']
        assert manifest['protocol_sha256'] == hashlib.sha256((root/'protocol.json').read_bytes()).hexdigest()
        expected = set(itertools.product(group['config']['controllers'], group['config']['information_modes']))
        actual = {(x['controller'], x['information_mode']) for x in manifest['results']}
        assert actual == expected and len(actual) == len(manifest['results'])
        report = audit.audit_directory(directory)
        groups.append(report)
        arrays_by_mode = {}
        for result in manifest['results']:
            name = audit.base.name_for(result)
            with np.load(directory/f'{name}.npz') as f: arrays = dict(f)
            check = audit.base.Check()
            margins = replay_margins(arrays, group['config'], check, directory/f'{name}-physics-audit.npz')
            row = dict(group=group['path'], metrics=result, actual_margins=margins,
                       margin_checks=check.count, margin_errors=check.errors)
            rows.append(row)
            arrays_by_mode.setdefault(result['information_mode'], []).append((result['controller'], arrays))
        for mode, records in arrays_by_mode.items():
            common = min(len(a['inputs']) for _, a in records)
            prefixes.append(dict(group=group['path'], mode=mode, common_steps=common,
                                 quality={c: prefix_metrics(a, group['config'], common) for c, a in records}))
        print(f'Audited {group["path"]}', flush=True)
    assert len(rows) == protocol['conditions'] == 22
    errors = [e for g in groups for e in g['errors']] + [e for r in rows for e in r['margin_errors']]
    record = dict(planned=22, recorded=len(rows), completed=sum(r['metrics']['completed'] for r in rows),
                  applied_control_steps=sum(r['metrics']['executed_steps'] for r in rows),
                  passed_data_integrity=not errors, errors=errors,
                  audit_checks=sum(g['checks'] for g in groups)+sum(r['margin_checks'] for r in rows),
                  physics_rate_replay_steps=sum(r['actual_margins']['physics_steps'] for r in rows),
                  rows=rows, groups=groups, common_prefix_comparisons=prefixes,
                  scope=protocol['scope'], analysis_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    (root/'analysis.json').write_text(json.dumps(record, indent=2, allow_nan=False)+'\n')
    lines=['# Frozen prospective-route evaluation', '', f"{record['completed']}/22 complete; all22 planned records retained. Data integrity: {'PASS' if not errors else 'FAIL'}.", '',
           'All values below cover each run\'s full observed record; completion is separate. Objective comparisons on equal duration are retained in `analysis.json`. Seeds only vary packet loss; they are not distinct physical models.', '',
           '| Group | Objective / information | Steps | Box outside FOV | Area relative RMS | Standoff RMS [m] | Soft outer max [m] | Actual tilt overrun [deg, 2 ms] |',
           '|---|---|---:|---:|---:|---:|---:|---:|']
    for r in rows:
        m=r['metrics']; margin=r['actual_margins']['actual_roll_pitch_margin_deg']
        area=m['framing_area_relative_error_rms_valid_only']
        lines.append(f"| {r['group']} | {m['controller']} / {m['information_mode']} | {m['executed_steps']}/180 | {100*m['car_box_out_of_physical_fov_fraction']:.2f}% | {area:.3f} | {m['framing_center_standoff_rmse_m']:.3f} | {m['framing_outer_region_max_violation_m']:.4f} | {margin['maximum_violation']:.5f} |")
    lines+=['', 'Actual altitude/speed/attitude/center-depth margins and actuator limits are reported independently in `analysis.json`; physical state violations do not invalidate faithfully recorded evidence. Two new deterministic routes and three loss seeds are a limited prospective test, not a general robustness proof. No controller parameters were retuned.']
    (root/'comparison.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps({k:record[k] for k in ['planned','completed','applied_control_steps','audit_checks','passed_data_integrity']}))
    if errors: raise SystemExit(1)


if __name__ == '__main__': main()
