"""Matched saved-NLP solves: automatic scaling versus fixed positive cost scale."""
from pathlib import Path
import argparse,json,time
import casadi as ca
import numpy as np


def main():
 p=argparse.ArgumentParser();p.add_argument('case',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
 summary=json.loads((a.case/'summary.json').read_text());capture=summary['captures'][-1];folder=a.case/f"failure-{capture['index']:02d}";fun=ca.Function.load(str(folder/'nlp.casadi'));data=np.load(folder/'iterate.npz')
 x=ca.MX.sym('x',len(data['x']));params=ca.MX.sym('p',len(data['p']));f,g,lo,hi=fun(x,params)
 derivative=ca.Function('deriv',[x,params],[ca.gradient(f,x),ca.jacobian(g,x)])
 reports=[]
 for variant in ['automatic','fixed_0p1']:
  opts={'print_time':False,'expand':True,'ipopt':{'print_level':0,'max_iter':250,'mu_strategy':'adaptive'}}
  if variant=='fixed_0p1':opts['ipopt'].update(nlp_scaling_method='none',obj_scaling_factor=.1)
  solver=ca.nlpsol('replay','ipopt',{'x':x,'p':params,'f':f,'g':g},opts)
  start=time.perf_counter();sol=solver(x0=data['initial'],p=data['p'],lbg=data['lbg'],ubg=data['ubg']);elapsed=time.perf_counter()-start
  primal=np.asarray(sol['x']).ravel();values=np.asarray(sol['g']).ravel();lam=np.asarray(sol['lam_g']).ravel();grad,jac=derivative(primal,data['p']);stat=np.asarray(grad).ravel()+np.asarray(jac).T@lam
  residual=float(np.maximum(np.maximum(data['lbg']-values,values-data['ubg']),0).max());stats=solver.stats();finite=bool(np.isfinite(primal).all() and np.isfinite(values).all())
  accepted=bool(stats['success'] and finite and residual<=summary['config']['constraint_tolerance'])
  report=dict(variant=variant,status=stats['return_status'],accepted=accepted,iterations=stats['iter_count'],residual=residual,raw_stationarity=float(np.abs(stat).max()),objective=float(sol['f']),wall_s=elapsed,original_failed_iterate_max_difference=float(np.abs(primal-data['x']).max()),options=opts)
  reports.append(report);np.savez_compressed(a.output/(variant+'.npz'),x=primal,lam_g=lam,g=values,stationarity=stat)
  print(json.dumps(report),flush=True)
 (a.output/'summary.json').write_text(json.dumps(dict(source_case=str(a.case),step=capture['step'],scope='Same serialized mathematical NLP, same initial primal, bounds and250 iterations. Fixed0.1 objective scale is positive and does not change the argmin or relative weights. This is a diagnostic replay; original-iterate difference is reported explicitly. No command executed.',results=reports),indent=2)+'\n')
if __name__=='__main__':main()
