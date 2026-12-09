"""RK4-stage clipping diagnostics for the unchanged illustrative plant parameters."""
import numpy as np
from drone_following.inner_loop_model import _make_rhs, _make_desired_kinematics

def clipping(X,U,dt):
 rhs=_make_rhs(1.,np.array([.02,.02,.04]),25.,np.array([.8,.8,.3]),np.array([2.,2.,1.]),np.array([.35,.35,.25]),9.81)
 desired=_make_desired_kinematics(); limits=np.array([.8,.8,.3]);h=dt/5
 def rotation(x):
  yaw,roll,pitch=x[6:9];cy,sy,cr,sr,cp,sp=np.cos(yaw),np.sin(yaw),np.cos(roll),np.sin(roll),np.cos(pitch),np.sin(pitch)
  return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
 def requested(x,u):
  R=rotation(x);rd,wd=desired(u[:3]+[0,0,9.81],x[12]);rd=np.array(rd);wd=np.array(wd).ravel()*u[3];om=x[9:12]
  skew=rd.T@R-R.T@rd;vee=np.array([skew[2,1],skew[0,2],skew[1,0]])
  return -np.array([2,2,1])*.5*vee-np.array([.35,.35,.25])*(om-R.T@rd@wd)+np.cross(om,np.array([.02,.02,.04])*om)
 req=[]
 for j in range(U.shape[1]):
  x=X[:,j].copy();u=U[:,j]
  for sub in range(5):
   k1=np.array(rhs(x,u)).ravel();x2=x+h/2*k1;k2=np.array(rhs(x2,u)).ravel();x3=x+h/2*k2;k3=np.array(rhs(x3,u)).ravel();x4=x+h*k3;k4=np.array(rhs(x4,u)).ravel()
   req.extend(requested(s,u) for s in (x,x2,x3,x4));x=x+h/6*(k1+2*k2+2*k3+k4)
 req=np.array(req);gap=np.abs(np.abs(req)-limits);regime=np.where(req>limits,1,np.where(req<-limits,-1,0))
 return {'rk4_evaluations':len(req),'max_abs_requested_torque_Nm':np.abs(req).max(axis=0).tolist(),'clip_fraction_by_axis':np.mean(regime!=0,axis=0).tolist(),'minimum_distance_to_clip_Nm_by_axis':gap.min(axis=0).tolist(),'evaluations_within_1e_4_Nm':int(np.sum(gap.min(axis=1)<1e-4)),'evaluations_within_1e_3_Nm':int(np.sum(gap.min(axis=1)<1e-3)),'branch_changes_in_evaluation_order':np.sum(np.diff(regime,axis=0)!=0,axis=0).tolist()}

