"""Independent complete timing/physics audit plus all new input-block equalities."""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
from audit_application_alignment import audit_case
from audit_tracking_results import Check
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from run_schedule_blocking import verify


def check_blocks(arrays,events,block,cfg,check):
    horizon=cfg['horizon'];tolerance=cfg['constraint_tolerance'];maximum=0.
    accepted=[e for e in events if e['solver']['accepted']]
    for i,U in enumerate(arrays['control_predictions']):
        for start in range(0,horizon,block):
            difference=U[:,start:min(start+block,horizon)]-U[:,start:start+1]
            maximum=max(maximum,float(np.max(np.abs(difference))))
            check.require(np.max(np.abs(difference))<=tolerance,f'All four channels blocked: decision{i}, start{start}')
        ready=accepted[i]['applied_step'];stop=min(ready+block,len(arrays['inputs']))
        check.close(arrays['inputs'][ready:stop],np.repeat(U[:,0][None,:],stop-ready,axis=0),f'Actual first-block schedule{i}',atol=tolerance)
        # Same input and model must now give the same predicted first-block endpoint.
        check.require(np.max(np.abs(accepted[i]['hold_vs_plan_state13_difference']))<=10*tolerance,f'Planned and executed-hold predictor match{i}')
    return dict(block_steps=block,blocks=[[k,min(k+block,horizon)] for k in range(0,horizon,block)],
                maximum_accepted_input_equality_residual=maximum,accepted_plans=len(accepted))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('archive',type=Path);root=p.parse_args().archive
    protocol=json.loads((root/'protocol.json').read_text());verify(protocol);rows=[]
    for spec in protocol['rows']:
        directory=root/spec['path'];cfg=dict(protocol['config']);cfg['information_modes']=[spec['mode']]
        manifest=json.loads((directory/'summary.json').read_text())
        assert manifest['protocol_sha256']==hashlib.sha256((root/'protocol.json').read_bytes()).hexdigest()
        assert manifest['study_source_sha256']==protocol['source_sha256']
        row=audit_case(directory,cfg,spec['mode'],spec['delay_steps'],spec['arm']);check=Check()
        with np.load(directory/'trajectory.npz') as f:arrays=dict(f)
        events=json.loads((directory/'decisions.json').read_text())
        row['blocks']=check_blocks(arrays,events,spec['input_block_steps'],cfg,check)
        check.require(row['metrics']['input_block_steps']==spec['delay_steps'],'Match declared physical update period')
        check.require(row['metrics']['input_blocks']==row['blocks']['blocks'],'Recorded block tail')
        row['spec']=spec;row['checks']+=check.count;row['errors']+=check.errors;row['passed_data_integrity']=not row['errors'];rows.append(row)
        print(f'Audited {spec["path"]}: {len(row["errors"])} errors',flush=True)
    errors=[e for r in rows for e in r['errors']]
    report=dict(planned=8,recorded=len(rows),completed=sum(r['metrics']['completed'] for r in rows),checks=sum(r['checks'] for r in rows),
                passed_data_integrity=not errors,errors=errors,physical_intervals=sum(r['metrics']['executed_steps'] for r in rows),rows=rows)
    verify(protocol);(root/'audit.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='rows'}));assert len(rows)==8
    if errors:raise SystemExit(1)


if __name__=='__main__':main()
