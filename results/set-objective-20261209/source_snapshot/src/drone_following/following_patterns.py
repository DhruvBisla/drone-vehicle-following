"""Operator-requested rear-quarter references, separate from vehicle prediction."""
from dataclasses import dataclass,asdict
import numpy as np


@dataclass(frozen=True)
class ShotSchedule:
    kind: str='steady'
    beta_deg: float=0.
    from_deg: float=0.
    start_s: float=6.
    duration_s: float=6.

    def __post_init__(self):
        if self.kind not in ('steady','step','quintic'):
            raise ValueError('Unknown shot schedule kind')
        if not np.isfinite([self.beta_deg,self.from_deg,self.start_s,self.duration_s]).all() or self.start_s<0 or self.duration_s<=0:
            raise ValueError('Finite bearings and positive transition duration required')

    def to_dict(self):return asdict(self)

    def evaluate(self,times):
        t=np.asarray(times,dtype=float);zero=np.zeros_like(t);target=np.deg2rad(self.beta_deg)
        if self.kind=='steady':return zero+target,zero.copy(),zero.copy()
        start=np.deg2rad(self.from_deg);delta=target-start
        if self.kind=='step':
            # Pose step with finite transport feedforward. No ideal impulse is
            # invented by numerically differentiating the discontinuity.
            return np.where(t>=self.start_s-1e-12,target,start),zero.copy(),zero.copy()
        s=np.clip((t-self.start_s)/self.duration_s,0.,1.)
        return (start+delta*(10*s**3-15*s**4+6*s**5),
                delta*(30*s**2-60*s**3+30*s**4)/self.duration_s,
                delta*(60*s-180*s**2+120*s**3)/self.duration_s**2)


def pattern_reference(car,times,schedule,rho=12.,height=None,center_height=.75,
                      yaw_rate=None,yaw_acceleration=None,car_acceleration=None):
    """Complete chain rule; yaw derivatives come only from supplied prediction.

    Explicit derivative overrides are used for offline analytic-route checks,
    never by the controller. A CV forecast has constant yaw and zero yaw rate.
    """
    car=np.asarray(car);times=np.asarray(times);height=rho*np.tan(np.deg2rad(25)) if height is None else height
    if times.ndim!=1 or not len(times) or car.shape!=(len(times),7) or not np.isfinite(car).all() or not np.isfinite(times).all():
        raise ValueError('Require finite N timestamps and an N by7 car array')
    if len(times)>1 and np.any(np.diff(times)<=0):raise ValueError('Timestamps must strictly increase')
    if not np.isfinite([rho,height,center_height]).all() or rho<=0 or height<=0 or center_height<0:
        raise ValueError('Invalid reference geometry')
    beta,bd,bdd=schedule.evaluate(times);psi=car[:,6]
    gradient=lambda v:np.gradient(v,times,axis=0,edge_order=1) if len(times)>1 else np.zeros_like(v)
    rate=gradient(np.unwrap(psi)) if yaw_rate is None else np.broadcast_to(yaw_rate,times.shape)
    # Remove roundoff when every supplied heading is identical.
    if yaw_rate is None and np.all(psi==psi[0]):rate=np.zeros_like(times)
    angular_acc=gradient(rate) if yaw_acceleration is None else np.broadcast_to(yaw_acceleration,times.shape)
    accel=gradient(car[:,3:6]) if car_acceleration is None else np.broadcast_to(car_acceleration,(len(times),3))
    r=np.column_stack([-rho*np.cos(beta),rho*np.sin(beta),np.full_like(beta,height)])
    rb=np.column_stack([rho*np.sin(beta),rho*np.cos(beta),np.zeros_like(beta)])
    rbb=np.column_stack([rho*np.cos(beta),-rho*np.sin(beta),np.zeros_like(beta)])
    J=lambda v:np.column_stack([-v[:,1],v[:,0],np.zeros(len(v))])
    def rotate(v):
        c,s=np.cos(psi),np.sin(psi)
        return np.column_stack([c*v[:,0]-s*v[:,1],s*v[:,0]+c*v[:,1],v[:,2]])
    position=car[:,:3]+[0,0,center_height]+rotate(r)
    velocity=car[:,3:6]+rotate(rate[:,None]*J(r)+bd[:,None]*rb)
    acceleration=accel+rotate(angular_acc[:,None]*J(r)+rate[:,None]**2*J(J(r))+2*(rate*bd)[:,None]*J(rb)+bdd[:,None]*rb+bd[:,None]**2*rbb)
    return dict(position=position,velocity=velocity,acceleration=acceleration,beta=beta,beta_dot=bd,beta_ddot=bdd,
                car_yaw_rate=rate,relative=r,nominal_yaw=psi-beta)
