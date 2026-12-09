"""Opt-in shot references in the frozen fixed-reference MPC objective."""
import casadi as ca
import numpy as np
from .tracking_mpc import TrackingMPCController
from .following_patterns import ShotSchedule,pattern_reference


class PatternMPCController(TrackingMPCController):
    def __init__(self,*args,shot_schedule=None,**kwargs):
        if kwargs.get('following_objective','fixed')!='fixed':
            raise ValueError('Pattern study requires the fixed-reference objective')
        super().__init__(*args,**kwargs)
        self.shot_schedule=shot_schedule
        if shot_schedule is not None:
            if not isinstance(shot_schedule,ShotSchedule):raise ValueError('Require a ShotSchedule')
            self.pattern_refp=self.opti.parameter(3,self.n+1)
            self.pattern_refv=self.opti.parameter(3,self.n+1)
            self.opti.minimize(ca.substitute([self.opti.f],[self.refp,self.refv],[self.pattern_refp,self.pattern_refv])[0])

    def _solve_once(self,drone_state,prediction,attitude_rpy=None,**feedback):
        refs=None
        if self.shot_schedule is not None:
            rows=np.array([np.r_[p.position,p.velocity,p.yaw] for p in prediction])
            times=np.array([p.timestamp for p in prediction])
            rho=self.d_ref*np.cos(np.deg2rad(self.tilt_deg));h=self.d_ref*np.sin(np.deg2rad(self.tilt_deg))
            refs=pattern_reference(rows,times,self.shot_schedule,rho,h,self.target_height_m)
            self.opti.set_value(self.pattern_refp,refs['position'].T)
            self.opti.set_value(self.pattern_refv,refs['velocity'].T)
        result=super()._solve_once(drone_state,prediction,attitude_rpy,**feedback)
        if refs is not None:
            result.diagnostics['shot_schedule']=self.shot_schedule.to_dict()
            result.diagnostics['pattern_reference']={k:v.tolist() for k,v in refs.items()}
            result.diagnostics['pattern_reference_times_s']=times.tolist()
        return result
