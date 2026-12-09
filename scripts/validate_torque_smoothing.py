"""Hard-plant validation of a fixed 0.001 Nm predictor regularization."""
import argparse,hashlib,json
from pathlib import Path
import casadi as ca
import numpy as np
import validate_inner_loop_prediction as v
from drone_following.inner_loop_model import make_inner_loop_step
ROOT=Path(__file__).resolve().parents[1]


def main():
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
 files=['scripts/validate_torque_smoothing.py','scripts/validate_inner_loop_prediction.py','src/drone_following/inner_loop_model.py','src/drone_following/mujoco_plant.py','models/tracking_quadrotor.xml']
 hashes={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in files}
 v.MODEL_ORDER=('hard','smooth');functions={'hard':make_inner_loop_step(),'smooth':make_inner_loop_step(torque_smoothing_Nm=.001)}
 cases=v.predefined_scenarios();t=np.arange(100)*.1
 commands=np.column_stack([4*np.sin(2*np.pi*.6*t),3*np.sin(2*np.pi*.8*t+.4),.5*np.sin(2*np.pi*.3*t),2*np.where((np.floor(t/.4).astype(int)%2)==0,1,-1)])
 cases.append(dict(name='frequent_saturation_reversals',group='stress',commands=commands,recipe='ax=4sin(2pi*.6t), ay=3sin(2pi*.8t+.4), az=.5sin(2pi*.3t); yaw command alternates +/-2 every.4s, starting positive.',command_checks=v.check_commands(commands)))
 criteria={'terminal_position_rmse_increase_m':.005,'terminal_attitude_rmse_increase_deg':.1,'one_step_velocity_rmse_increase_mps':.005}
 (a.output/'protocol.json').write_text(json.dumps(dict(epsilon_Nm=.001,pointwise_torque_error_bound_Nm=.0005,criteria=criteria,source_sha256=hashes,scope='Five prior predefined exogenous cases plus one added saturation-focused case. Coefficient and absolute error-increase checks fixed before this run; no fitting. Same hard-clipped MuJoCo plant, no future-state resets inside2s windows.',recipes=[{k:x for k,x in c.items() if k!='commands'} for c in cases]),indent=2)+'\n')
 results=[];checks=[]
 for case in cases:
  arrays,meta=v.simulate(case['commands']);again,_=v.simulate(case['commands'])
  assert np.array_equal(arrays['truth_state13'],again['truth_state13']) and np.array_equal(arrays['truth_quaternion_wxyz'],again['truth_quaternion_wxyz'])
  metrics=v.predict_and_measure(arrays,functions);np.savez_compressed(a.output/(case['name']+'.npz'),**arrays)
  hard,smooth=metrics['hard'],metrics['smooth']
  increases=[smooth['rollout_terminal_2s']['position_vector_rmse_m']-hard['rollout_terminal_2s']['position_vector_rmse_m'],smooth['rollout_terminal_2s']['attitude_geodesic_rmse_deg']-hard['rollout_terminal_2s']['attitude_geodesic_rmse_deg'],smooth['one_step']['velocity_vector_rmse_mps']-hard['one_step']['velocity_vector_rmse_mps']]
  passed=all(x<=lim for x,lim in zip(increases,criteria.values()));checks.append(passed)
  results.append(dict(name=case['name'],group=case['group'],metrics=metrics,plant=meta,error_increases=dict(zip(criteria,increases)),passed=passed));print(json.dumps({'case':case['name'],'passed':passed,'error_increases':increases}),flush=True)
 for L in [.3,.8]:
  z=ca.MX.sym('z');f=.5*(ca.sqrt((z+L)**2+1e-6)-ca.sqrt((z-L)**2+1e-6));fn=ca.Function('s',[z],[f,ca.jacobian(f,z),ca.hessian(f,z)[0]])
  for q in np.r_[np.linspace(-3,3,1001),-L,L]:
   val,d,h=map(float,fn(q));assert abs(val)<=L+1e-12 and abs(val-np.clip(q,-L,L))<=.0005+1e-12 and np.isfinite([val,d,h]).all()
 assert all(hashlib.sha256((ROOT/n).read_bytes()).hexdigest()==h for n,h in hashes.items())
 (a.output/'summary.json').write_text(json.dumps(dict(passed=all(checks),actual_steps=600,reintegrated_steps=600,bounded_smoothing_checks=True,source_hashes_unchanged=True,results=results),indent=2)+'\n')
 if not all(checks):raise SystemExit(2)
if __name__=='__main__':main()
