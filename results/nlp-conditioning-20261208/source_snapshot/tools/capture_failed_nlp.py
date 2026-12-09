"""Reproduce one archived run and save exact failure NLPs without changing solves."""
import argparse,hashlib,json,runpy,time
from pathlib import Path
import casadi as ca
import numpy as np
from drone_following.tracking_mpc import TrackingMPCController
from drone_following.controller import SolveFailure
from inner_loop_diagnostic_metrics import clipping
ROOT=Path(__file__).resolve().parents[1]


def clean(v):
    if isinstance(v,dict):return {k:clean(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,(float,np.floating)):return float(v) if np.isfinite(v) else None
    if isinstance(v,np.integer):return int(v)
    return v


def main():
    p=argparse.ArgumentParser();p.add_argument('--controller',required=True);p.add_argument('--mode',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=False)
    source=ROOT/'results/cold-restart-matrix-20261208/team_route'
    cfg=json.loads((source/'summary.json').read_text())['config']
    numerical={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in (ROOT/'src/drone_following').glob('*.py')}
    runner=runpy.run_path(str(ROOT/'scripts/run_tracking_experiment.py'));original=TrackingMPCController._solve_once;captures=[]
    def wrapped(self,*args,**kwargs):
        try:return original(self,*args,**kwargs)
        except SolveFailure:
            o=self.opti;read=o.debug.value;folder=a.output/f'failure-{len(captures):02d}';folder.mkdir()
            x=np.asarray(read(o.x)).ravel();params=np.asarray(read(o.p)).ravel();initial=np.asarray(read(o.x,o.initial())).ravel();lam=np.asarray(read(o.lam_g)).ravel()
            fun=ca.Function('saved_nlp',[o.x,o.p],[o.f,o.g,o.lbg,o.ubg]);fun.save(str(folder/'nlp.casadi'))
            f,g,lo,hi=fun(x,params);g=np.asarray(g).ravel();lo=np.asarray(lo).ravel();hi=np.asarray(hi).ravel()
            deriv=ca.Function('derivatives',[o.x,o.p],[ca.gradient(o.f,o.x),ca.jacobian(o.g,o.x)])
            grad,jac=deriv(x,params);grad=np.asarray(grad).ravel();J=np.asarray(jac);stat=grad+J.T@lam
            res=np.maximum(np.maximum(lo-g,g-hi),0)
            active=(np.isfinite(lo)&np.isfinite(hi)&(lo==hi)) | (np.minimum(np.abs(g-lo),np.abs(g-hi))<1e-5)
            singular=np.linalg.svd(J[active],compute_uv=False);positive=singular[singular>1e-10*singular.max()]
            X=np.asarray(read(self.X));U=np.asarray(read(self.U))
            scales=np.r_[np.tile([10,10,10,15,15,15,1,1,1,2,2,2,1],self.n+1),np.tile([6,6,6,2],self.n),np.ones(len(x)-self.nx*(self.n+1)-4*self.n)]
            col=np.linalg.norm(J,axis=0);row=np.linalg.norm(J,axis=1)
            record=dict(index=len(captures),stats=o.stats(),objective=float(f),max_constraint_residual=float(res.max()),stationarity_max=float(np.abs(stat).max()),gradient_abs_max=float(np.abs(grad).max()),
                nonzero_jacobian_column_norm_range=[float(col[col>0].min()),float(col.max())],nonzero_jacobian_row_norm_range=[float(row[row>0].min()),float(row.max())],
                active_rows=int(active.sum()),active_jacobian_shape=list(J[active].shape),numerical_rank=int(len(positive)),active_jacobian_nonzero_condition=float(positive.max()/positive.min()),
                worst_stationarity=[dict(index=int(i),value=float(stat[i]),description=o.debug.x_describe(int(i))) for i in np.argsort(np.abs(stat))[-6:][::-1]],
                worst_constraints=[dict(index=int(i),residual=float(res[i]),description=o.debug.g_describe(int(i))) for i in np.argsort(res)[-6:][::-1]],
                clipping=clipping(X,U,self.dt),initial_state=np.asarray(read(self.initial)).ravel(),warm_start_max_constraint_residual=float(np.maximum(np.maximum(lo-np.asarray(fun(initial,params)[1]).ravel(),np.asarray(fun(initial,params)[1]).ravel()-hi),0).max()))
            np.savez_compressed(folder/'iterate.npz',x=x,p=params,initial=initial,lam_g=lam,g=g,lbg=lo,ubg=hi,X=X,U=U,gradient=grad,stationarity=stat,variable_scales=scales)
            (folder/'diagnosis.json').write_text(json.dumps(clean(record),indent=2)+'\n');captures.append(clean(record));print(json.dumps({'failure':len(captures),'stationarity':record['stationarity_max'],'primal':record['max_constraint_residual']}),flush=True)
            raise
    TrackingMPCController._solve_once=wrapped
    try:
        car=runner['car_trajectory'](round(cfg['duration_s']/cfg['dt'])+cfg['horizon']+1,cfg['dt'],cfg['scenario'])
        metrics,logs,arrays=runner['run'](a.controller,'mujoco_rigid_body',a.mode,cfg,car)
    finally:TrackingMPCController._solve_once=original
    name=f'{a.controller}--mujoco_rigid_body--{a.mode}';old=np.load(source/(name+'.npz'))
    identical={k:bool(np.array_equal(old[k],arrays[k],equal_nan=True)) for k in old.files};assert all(identical.values()),identical
    assert all(hashlib.sha256((ROOT/n).read_bytes()).hexdigest()==h for n,h in numerical.items())
    for item in captures:
        state=np.array(item['initial_state']);match=np.flatnonzero(np.all(np.isclose(arrays['drone'][:,:7],state[:7],rtol=0,atol=1e-12),axis=1));assert len(match)==1;item['step']=int(match[0])
    (a.output/'summary.json').write_text(json.dumps(clean(dict(controller=a.controller,mode=a.mode,config=cfg,numerical_sources=numerical,all_arrays_bitwise_identical=identical,captures=captures,scope='Exact archived closed-loop replay; observability only. No changed objective/model/bounds or execution policy. Saved failed iterates were never executed.')),indent=2)+'\n')
    print('Saved '+str(a.output),flush=True)
if __name__=='__main__':main()
