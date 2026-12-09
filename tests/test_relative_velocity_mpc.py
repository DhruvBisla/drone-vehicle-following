import json,sys
from pathlib import Path
import casadi as ca
import numpy as np
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'));sys.path.insert(0,str(ROOT/'tools'))
from drone_following.relative_velocity_mpc import RelativeVelocityMPCController,forecast_motion,relative_velocity_residual
from drone_following.tracking_mpc import TrackingMPCController
from drone_following.state import CarState
from run_set_objective_study import controller_for
from run_pattern_study import case_config,ShotSchedule
from run_turning_diagnosis import causal_channel
from forecast_execution import simulate


def config():
    cfg=json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text())
    cfg=case_config(cfg,'smooth_lane_change',ShotSchedule());cfg.update(horizon=3,duration_s=.2)
    return cfg


def test_rotating_relative_equilibrium_and_zero_rate():
    rng=np.random.default_rng(7)
    for yaw in [-3.,-.2,0.,2.9]:
        R=np.array([[np.cos(yaw),-np.sin(yaw),0],[np.sin(yaw),np.cos(yaw),0],[0,0,1]])
        r=rng.normal(size=(7,3));center=np.array([2.,4.,.75]);p=r@R.T+center;vc=np.array([4.,1.,0.]);w=.3
        v=vc+w*np.cross([0,0,1],p-center)
        np.testing.assert_allclose(relative_velocity_residual(p,v,center,vc,w),0,atol=1e-15)
        disturbed=v+rng.normal(size=v.shape)
        world=relative_velocity_residual(p,disturbed,center,vc,w)
        rdot=(disturbed-vc)@R-w*np.cross([0,0,1],r)
        np.testing.assert_allclose(np.linalg.norm(world,axis=1),np.linalg.norm(rdot,axis=1),atol=2e-15)
        np.testing.assert_array_equal(relative_velocity_residual(p,disturbed,center,vc,0.),disturbed-vc)


def test_rate_wrap_terminal_bootstrap_and_invalid_times():
    t=4.+np.arange(5)*.1;psi=np.angle(np.exp(1j*(3.13+.4*(t-t[0]))))
    prediction=[CarState(tt,np.zeros(3),np.array([4.,0,0]),p) for tt,p in zip(t,psi)]
    np.testing.assert_allclose(forecast_motion(prediction)[2],.4,atol=1e-14)
    for bad in [prediction[:1],[prediction[0],prediction[0]],[prediction[1],prediction[0]]]:
        with pytest.raises(ValueError):forecast_motion(bad)
    p,_=causal_channel(3,.1).predict(0,CarState(0.,np.zeros(3),np.array([4.,0,0]),3.13))
    np.testing.assert_array_equal(forecast_motion(p)[2],0.)


@pytest.mark.parametrize('mode',['fixed','region','region_area'])
def test_objective_only_replacement_and_terminal_independent_numpy(mode):
    c=controller_for(config(),mode);n=c.n;rng=np.random.default_rng(4)
    symbols=[c.X,c.U,c.slack,c.refp,c.refv,c.car,c.car_yaw,c.outer_slack,c.last_input,c.forecast_velocity,c.forecast_yaw_rate]
    values=[rng.normal(size=s.shape) for s in symbols]
    if c.region_slack is not None:symbols.append(c.region_slack);values.append(rng.random(c.region_slack.shape))
    values[0][:3]=np.array([-12.,0,6.35])[:,None]+rng.normal(scale=.2,size=(3,n+1))
    values[0][3:6]=rng.normal(size=(3,n+1))+np.array([4.,0,0])[:,None]
    values[0][6:]=0.;values[5][:]=0.;values[6][:]=.2;values[10][:]=.25
    fun=ca.Function('costs',symbols,[c.original_objective,c.opti.f])
    old,new=map(float,fun(*values));x=values[0];car=values[5];vc=values[9];w=values[10].ravel()
    independent=np.column_stack([x[3]-vc[0]+w*(x[1]-car[1]),x[4]-vc[1]-w*(x[0]-car[0]),x[5]-vc[2]])
    weights=np.ones(n);weights[-1]=c.weights['terminal']
    delta=np.sum(weights*(np.sum(independent[1:]**2,axis=1)-np.sum((x[3:6,1:]-values[4][:,1:])**2,axis=0)))/9
    np.testing.assert_allclose(new-old,delta,atol=1e-9)
    assert not ca.depends_on(c.opti.f,c.refv)
    assert not ca.depends_on(c.opti.g,c.forecast_velocity) and not ca.depends_on(c.opti.g,c.forecast_yaw_rate)
    if mode!='fixed':assert not ca.depends_on(c.opti.f,c.refp)
    # Full objective derivatives, including position dependence of the new term.
    gradient=ca.Function('grad',symbols,[ca.gradient(c.opti.f,ca.vec(c.X))])
    grad=np.asarray(gradient(*values)).reshape(c.X.shape,order='F')
    for component,stage in [(0,1),(1,n),(3,1),(4,n)]:
        eps=1e-5;values[0][component,stage]+=eps;plus=float(fun(*values)[1]);values[0][component,stage]-=2*eps;minus=float(fun(*values)[1]);values[0][component,stage]+=eps
        np.testing.assert_allclose((plus-minus)/(2*eps),grad[component,stage],atol=2e-6)


def test_preferred_cost_zero_inside_no_position_reference_dependency():
    c=controller_for(config(),'region');bounds=c.region
    for r in [[-12,0,6],[-7,3,9],[-14,-3,5.2]]:
        face=np.r_[np.maximum(np.array(r)-bounds['preferred_max'],0),np.maximum(bounds['preferred_min']-np.array(r),0)]
        assert np.sum((face/[2,2,1,2,2,1])**2)==0
    assert not ca.depends_on(c.opti.f,c.refp) and not ca.depends_on(c.opti.f,c.refv)


@pytest.mark.parametrize('mode',['fixed','region','region_area'])
def test_disabled_original_path_exact_regression(mode):
    cfg=config();wrapped=controller_for(cfg,mode,False)
    settings=dict(cfg['tracking_mpc'],**cfg['framing_mpc']);settings.update(visibility_target='box',following_objective='fixed' if mode=='fixed' else 'region')
    settings['weights']=dict(settings['weights'],image_area=float(mode=='region_area'))
    old=TrackingMPCController(cfg['horizon'],cfg['dt'],cfg['constraint_tolerance'],**settings)
    a=simulate(cfg,'current_state_cv',0,old,forecast_channel=causal_channel(cfg['horizon'],cfg['dt']))[2]
    b=simulate(cfg,'current_state_cv',0,wrapped,forecast_channel=causal_channel(cfg['horizon'],cfg['dt']))[2]
    for k in a:np.testing.assert_array_equal(a[k],b[k],err_msg=k)


@pytest.mark.parametrize('mode',['fixed','region','region_area'])
def test_active_short_closed_loop_timestamps_and_residual(mode):
    cfg=config();m,events,a,comm=simulate(cfg,'current_state_cv',0,controller_for(cfg,mode),forecast_channel=causal_channel(cfg['horizon'],cfg['dt']))
    assert m['completed']
    for k,e in enumerate(events):
        d=e['solver'];x=a['drone_predictions'][k].T;car=a['car_predictions'][k];w=d['relative_forecast_yaw_rate_rad_s']
        np.testing.assert_allclose(d['relative_velocity_times_s'],(k+np.arange(cfg['horizon']+1))*.1)
        np.testing.assert_allclose(w,comm[k]['source_estimated_yaw_rate_rad_s'],atol=2e-14)
        expected=x[:,3:6]-car[:,3:6]-np.asarray(w)[:,None]*np.cross([0,0,1],x[:,:3]-car[:,:3])
        np.testing.assert_allclose(d['prediction_relative_velocity_residual_mps'],expected,atol=1e-14)
        assert np.isfinite(d['objective_value'])


@pytest.mark.parametrize('mode',['fixed','region','region_area'])
def test_full_independent_cost_recomputation(mode):
    from set_objective_cost import components
    cfg=config();m,events,a,_=simulate(cfg,'current_state_cv',0,controller_for(cfg,mode),forecast_channel=causal_channel(cfg['horizon'],cfg['dt']))
    assert m['completed']
    for k,e in enumerate(events):
        d=e['solver'];cost=components(a['drone_predictions'][k],a['control_predictions'][k],a['car_predictions'][k],d['relative_forecast_yaw_rate_rad_s'],np.asarray(d['prediction_common_slack']),None if mode=='fixed' else np.asarray(d['prediction_region_slack_faces_m']),np.asarray(d['prediction_outer_slack_faces_m']),np.asarray(e['slew_reference_input']),cfg,mode)
        np.testing.assert_allclose(sum(cost.values()),d['objective_value'],atol=2e-10)


@pytest.mark.parametrize('mode',['fixed','region','region_area'])
def test_independent_audit_rejects_forecast_and_cost_corruption(mode):
    import copy
    from audit_set_objective import audit_forecast_and_relative,audit_costs_and_stage_slacks
    from audit_tracking_results import Check
    cfg=config();m,events,a,comm=simulate(cfg,'current_state_cv',0,controller_for(cfg,mode),forecast_channel=causal_channel(cfg['horizon'],cfg['dt']))
    a['selected_bearing_rad']=np.arctan2(a['framing_relative_position'][:,1],-a['framing_relative_position'][:,0])
    check=Check();audit_forecast_and_relative(a,events,comm,cfg,check);audit_costs_and_stage_slacks(a,events,cfg,mode,check);assert not check.errors
    altered=copy.deepcopy(events);altered[1]['solver']['relative_forecast_yaw_rate_rad_s'][-1]+=.01
    check=Check();audit_forecast_and_relative(a,altered,comm,cfg,check);assert check.errors
    altered=copy.deepcopy(events);altered[1]['solver']['objective_value']+=.1
    check=Check();audit_costs_and_stage_slacks(a,altered,cfg,mode,check);assert check.errors


def test_cold_retry_keeps_identical_relative_forecast_parameters(monkeypatch):
    from drone_following.controller import SolveFailure
    cfg=config();c=controller_for(cfg,'region');original=TrackingMPCController._solve_once;seen=[]
    def once(self,*args,**kwargs):
        seen.append((np.array(self.opti.debug.value(self.forecast_velocity)),np.array(self.opti.debug.value(self.forecast_yaw_rate))))
        if len(seen)==1:raise SolveFailure({'accepted':False,'reason':'Injected retry test','return_status':'Maximum_Iterations_Exceeded'})
        return original(self,*args,**kwargs)
    monkeypatch.setattr(TrackingMPCController,'_solve_once',once)
    m,events,_,_=simulate(cfg,'current_state_cv',0,c,forecast_channel=causal_channel(cfg['horizon'],cfg['dt']))
    assert m['completed'] and events[0]['solver']['recovery']['accepted']
    for a,b in zip(seen[0],seen[1]):np.testing.assert_array_equal(a,b)
