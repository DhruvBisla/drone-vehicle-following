"""One predictor approximation against an exactly captured NLP/warm start."""
import argparse,json,time
from pathlib import Path
import casadi as ca
import numpy as np
from drone_following.tracking_mpc import TrackingMPCController
from drone_following.controller import validate_solution


def main():
 p=argparse.ArgumentParser();p.add_argument('case',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
 meta=json.loads((a.case/'summary.json').read_text());cfg=meta['config'];r=meta['captures'][-1];folder=a.case/f"failure-{r['index']:02d}";data=np.load(folder/'iterate.npz');old=ca.Function.load(str(folder/'nlp.casadi'))
 settings=dict(cfg['tracking_mpc'],**cfg['framing_mpc']);settings.update(visibility_target='box',following_objective='fixed' if meta['controller']=='framing_fixed' else 'region',inner_loop_torque_smoothing_Nm=.001)
 settings['weights']=dict(settings['weights'],image_area=float(meta['controller']=='framing_region_area'))
 c=TrackingMPCController(cfg['horizon'],cfg['dt'],cfg['constraint_tolerance'],**settings);o=c.opti
 assert o.x.numel()==len(data['x']) and o.p.numel()==len(data['p'])
 o.set_value(o.p,data['p']);o.set_initial(o.x,data['initial'])
 new=ca.Function('candidate',[o.x,o.p],[o.f,o.g,o.lbg,o.ubg])
 for point in [data['initial'],data['x']]:
  before=old(point,data['p']);after=new(point,data['p']);assert abs(float(before[0])-float(after[0]))<=1e-7*max(1.,abs(float(before[0])))
  assert np.array_equal(np.asarray(before[2]),np.asarray(after[2])) and np.array_equal(np.asarray(before[3]),np.asarray(after[3]))
 start=time.perf_counter()
 try:sol=o.solve();reader=sol.value
 except RuntimeError:reader=o.debug.value
 elapsed=time.perf_counter()-start;stats=o.stats();x=np.asarray(reader(o.x)).ravel();g=np.asarray(reader(o.g)).ravel();lo=np.asarray(reader(o.lbg)).ravel();hi=np.asarray(reader(o.ubg)).ravel();lam=np.asarray(reader(o.lam_g)).ravel()
 X=np.asarray(reader(c.X));U=np.asarray(reader(c.U));slacks=[np.asarray(reader(v)) for v in [c.slack,c.region_slack,c.outer_slack] if v is not None]
 accepted=True
 try:validate_solution(X,U,slacks,g,lo,hi,stats['success'],cfg['constraint_tolerance'])
 except ValueError:accepted=False
 stat=np.asarray(reader(ca.gradient(o.f,o.x)+ca.jacobian(o.g,o.x).T@o.lam_g)).ravel()
 oldg=np.asarray(old(x,data['p'])[1]).ravel();record=dict(accepted=accepted,status=stats['return_status'],iterations=stats['iter_count'],wall_s=elapsed,epsilon_Nm=.001,max_constraint_residual=float(np.maximum(np.maximum(lo-g,g-hi),0).max()),raw_stationarity=float(np.abs(stat).max()),original_hard_predictor_constraint_residual=float(np.maximum(np.maximum(lo-oldg,oldg-hi),0).max()),objective=float(reader(o.f)),objective_and_bounds_unchanged=True,scope='Predictor torque approximation only; identical saved parameter and warm start. Same cost, constraints/bounds, solver and250 iterations. No command executed; hard-model residual reported separately.')
 np.savez_compressed(a.output/'iterate.npz',x=x,X=X,U=U,lam_g=lam,g=g,lbg=lo,ubg=hi,stationarity=stat)
 (a.output/'summary.json').write_text(json.dumps(record,indent=2)+'\n');print(json.dumps(record),flush=True)
if __name__=='__main__':main()
