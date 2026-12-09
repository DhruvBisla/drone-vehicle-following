"""Validated execution wrapper around the team's original nonlinear MPC.

The team camera has zero translational offset and a configurable fixed pitch.
It differs from the independent MuJoCo setup scene in configs/baseline.json.
"""
from dataclasses import dataclass
import time
import numpy as np
from .team_mpc import build_visual_mpc
from .state import DroneState


class SolveFailure(RuntimeError):
    def __init__(self, diagnostics):
        self.diagnostics = diagnostics
        super().__init__(diagnostics['reason'])


@dataclass
class ControlSolution:
    action: np.ndarray
    states: np.ndarray
    diagnostics: dict


def validate_solution(states, inputs, slacks, g, lower, upper, success, tolerance):
    if not success:
        raise ValueError('Solver did not report success')
    if np.any(np.isnan(lower)) or np.any(np.isnan(upper)):
        raise ValueError('Constraint bounds contain NaN')
    if any(not np.all(np.isfinite(a)) for a in [states, inputs, *slacks, g]):
        raise ValueError('Solver returned non-finite decision values or constraints')
    residual = float(max(0., np.max(lower-g), np.max(g-upper)))
    if residual > tolerance:
        raise ValueError(f'Constraint residual {residual:.3g} exceeds {tolerance:.3g}')
    return residual


class MPCController:
    def __init__(self, horizon=20, dt=.1, constraint_tolerance=1e-4, **model_config):
        if horizon < 2 or dt <= 0 or not np.isfinite(dt) or not np.isfinite(constraint_tolerance) or constraint_tolerance <= 0:
            raise ValueError('Require horizon >= 2, dt > 0 and positive constraint tolerance')
        if model_config.get('fov_mode', 'pyramid') != 'pyramid':
            raise ValueError('Checked wrapper currently supports pyramid FoV only; cone slack units differ')
        self.horizon, self.dt, self.tolerance = horizon, dt, constraint_tolerance
        (self.opti,self.X,self.U,self.ed,self.ef,self.ez,self.x0,
         self.pc,self.vc,self.yc) = build_visual_mpc(N=horizon,dt=dt,**model_config)
        self.previous = None

    def solve(self, drone_state: DroneState, predicted_car_states):
        #TODO: Agree on states, inputs, costs, constraints and terminal treatment.
        # Current integration retains the reviewed team's original formulation.
        #TODO: Build the finite-horizon problem and define solver-failure behavior.
        # The existing NLP is wrapped here; failed runs stop without applying debug iterates.
        #TODO: Return the first input plus solve status and diagnostic information.
        n = self.horizon
        if len(predicted_car_states) != n+1:
            raise ValueError('Prediction must contain N+1 car states')
        times = np.array([s.timestamp for s in predicted_car_states])
        if not np.allclose(np.diff(times), self.dt, rtol=0, atol=1e-8):
            raise ValueError('Prediction timestamps must match the controller sampling interval')
        x = np.r_[drone_state.position,drone_state.velocity,drone_state.yaw]
        o = self.opti
        o.set_value(self.x0,x)
        o.set_value(self.pc,np.array([s.position for s in predicted_car_states]).T)
        o.set_value(self.vc,np.array([s.velocity for s in predicted_car_states]).T)
        o.set_value(self.yc,np.array([s.yaw for s in predicted_car_states])[None,:])
        if self.previous is None:
            initial = np.tile(x[:,None],(1,n+1))
            initial[:3,:] += x[3:6,None]*np.arange(n+1)*self.dt
            o.set_initial(self.X,initial);o.set_initial(self.U,0)
            for v in (self.ed,self.ef,self.ez): o.set_initial(v,0)
        else:
            for variable,values in zip((self.X,self.U,self.ed,self.ef,self.ez),self.previous):
                o.set_initial(variable,np.hstack([values[:,1:],values[:,-1:]]))
        start = time.perf_counter()
        try:
            solution = o.solve()
            stats = o.stats()
            arrays = [np.asarray(solution.value(v)).reshape(shape) for v,shape in
                      zip((self.X,self.U,self.ed,self.ef,self.ez),((7,n+1),(4,n),(1,n),(1,n),(1,n)))]
            g = np.asarray(solution.value(o.g)).reshape(-1)
            lower = np.asarray(solution.value(o.lbg)).reshape(-1)
            upper = np.asarray(solution.value(o.ubg)).reshape(-1)
            residual = validate_solution(arrays[0],arrays[1],arrays[2:],g,lower,upper,
                                         stats.get('success',False),self.tolerance)
        except (RuntimeError,ValueError) as exc:
            try: stats = o.stats()
            except RuntimeError: stats = {}
            raise SolveFailure({'accepted':False,'reason':str(exc),'return_status':stats.get('return_status','exception'),
                                'solve_ms':1000*(time.perf_counter()-start)}) from exc
        self.previous = arrays
        diagnostics = {'accepted':True,'return_status':stats['return_status'],
            'solve_ms':1000*(time.perf_counter()-start),'max_constraint_residual':residual,
            'prediction_slack_max':{'distance_m2':float(np.max(arrays[2])),
                                    'fov_m':float(np.max(arrays[3])),
                                    'optical_depth_m':float(np.max(arrays[4]))}}
        return ControlSolution(arrays[1][:,0].copy(),arrays[0].copy(),diagnostics)
