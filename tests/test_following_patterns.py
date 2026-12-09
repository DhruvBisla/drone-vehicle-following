import json,sys
from pathlib import Path
import casadi as ca
import numpy as np
import pytest
from drone_following.following_patterns import ShotSchedule,pattern_reference
from drone_following.pattern_mpc import PatternMPCController
from drone_following.tracking_mpc import TrackingMPCController,following_references
from drone_following.state import CarState,DroneState
from drone_following.controller import SolveFailure,ControlSolution
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'))
from run_pattern_study import controller_for,case_config,SHOTS,design_checks
from run_application_alignment import simulate


def cfg():return json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text())


def test_schedule_default_is_rear_and_invalid_kind_is_rejected():
    assert ShotSchedule().kind=='steady'
    np.testing.assert_array_equal(ShotSchedule().evaluate([0,9,18]),np.zeros((3,3)))
    with pytest.raises(ValueError):ShotSchedule(kind='unknown')


def test_single_and_invalid_reference_timestamps():
    row=np.array([[0,0,0,4,0,0,0.]])
    r=pattern_reference(row,[0],ShotSchedule());np.testing.assert_array_equal(r['velocity'],[[4,0,0]])
    for t in [[0,0],[1,0],[0,float('nan')]]:
        with pytest.raises(ValueError):pattern_reference(np.repeat(row,2,axis=0),t,ShotSchedule())


def test_step_has_finite_transport_and_smooth_endpoint_rates():
    b,v,a=SHOTS['step'].evaluate([5.9,6.,6.1]);np.testing.assert_allclose(b,np.deg2rad([0,30,30]));assert not np.any(v) and not np.any(a)
    b,v,a=SHOTS['smooth'].evaluate([0,6,9,12,18]);np.testing.assert_allclose(b,np.deg2rad([0,0,15,30,30]))
    np.testing.assert_allclose(v[[0,1,3,4]],0,atol=1e-15);np.testing.assert_allclose(a[[0,1,3,4]],0,atol=1e-15)


@pytest.mark.parametrize('beta',[0,30,-30])
def test_static_geometry_and_lookat(beta):
    c=case_config(cfg(),'straight',ShotSchedule(beta_deg=beta));x=np.array(c['initial_state'])
    from drone_following.mujoco_plant import MuJoCoPlant
    from drone_following.target_geometry import car_box_corners
    plant=MuJoCoPlant(DroneState(x[:3],x[3:6],x[6]),.1)
    uv,depth=plant.camera_coordinates(np.array([0,0,.75]));np.testing.assert_allclose(uv,0,atol=1e-14)
    limit=np.tan(np.deg2rad([70,45])/2)
    for p in car_box_corners(np.zeros(3),0):
        u,d=plant.camera_coordinates(p);assert d>0 and np.all(abs(u)<limit)


def test_chain_rule_includes_car_turn_and_shot_rates():
    t=8.3+np.array([-1e-3,0,1e-3]);w=4/18
    car=np.column_stack([18*np.sin(w*t),18*(1-np.cos(w*t)),np.zeros(3),4*np.cos(w*t),4*np.sin(w*t),np.zeros(3),w*t])
    acc=np.column_stack([-w*car[:,4],w*car[:,3],np.zeros(3)])
    r=pattern_reference(car,t,SHOTS['smooth'],yaw_rate=w,yaw_acceleration=0,car_acceleration=acc)
    np.testing.assert_allclose((r['position'][2]-r['position'][0])/.002,r['velocity'][1],atol=2e-7,rtol=0)
    np.testing.assert_allclose((r['position'][2]-2*r['position'][1]+r['position'][0])/1e-6,r['acceleration'][1],atol=2e-7,rtol=0)


def test_no_future_turn_rate_in_cv_and_known_reference_rate_limits():
    t=np.arange(21)*.1+8;car=np.tile([1,2,0,3,1,0,.7],(21,1));car[:,:3]+=np.arange(21)[:,None]*.1*car[:,3:6]
    r=pattern_reference(car,t,SHOTS['smooth']);np.testing.assert_array_equal(r['car_yaw_rate'],0)
    d=design_checks(cfg())['analytic_true_route_offline_design']['straight']['smooth']
    assert abs(d['max_relative_speed_mps']-1.9634954)<1e-6
    assert abs(d['max_relative_acceleration_mps2']-1.0097064)<1e-6


def test_objective_substitution_and_all_constraints_identical():
    old=TrackingMPCController(horizon=3);new=PatternMPCController(horizon=3,shot_schedule=SHOTS['left'])
    assert old.opti.nx==new.opti.nx and old.opti.ng==new.opti.ng
    rng=np.random.default_rng(3)
    for c in [old,new]:
        c.opti.set_value(c.initial,np.zeros(9));c.opti.set_value(c.car,np.zeros((3,4)))
        c.opti.set_value(c.refp,np.ones((3,4)));c.opti.set_value(c.refv,np.ones((3,4))*2);c.opti.set_value(c.last_input,np.zeros(4))
    new.opti.set_value(new.pattern_refp,np.ones((3,4)));new.opti.set_value(new.pattern_refv,np.ones((3,4))*2)
    x=rng.normal(size=old.opti.nx)
    values=[]
    for c in [old,new]:
        f=ca.Function('v',[c.opti.x,c.opti.p],[c.opti.f,c.opti.g]);values.append(f(x,c.opti.value(c.opti.p)))
    for a,b in zip(*values):np.testing.assert_array_equal(np.array(a),np.array(b))


def test_none_exact_and_active_rear_cv_numerical_regression():
    c=case_config(cfg(),'straight',SHOTS['rear']);c['duration_s']=.3
    original=controller_for(c,None)
    # Original base controller with exactly the same settings/objective.
    settings=dict(c['tracking_mpc'],**c['framing_mpc'],visibility_target='box',following_objective='fixed')
    settings['weights']=dict(settings['weights'],image_area=0.)
    reference=TrackingMPCController(c['horizon'],c['dt'],c['constraint_tolerance'],**settings)
    a=simulate(c,'current_state_cv',0,reference)[2];b=simulate(c,'current_state_cv',0,original)[2]
    metrics,events,active,_=simulate(c,'current_state_cv',0,controller_for(c,SHOTS['rear']))
    for k in a:
        np.testing.assert_array_equal(a[k],b[k],err_msg=k)
        np.testing.assert_allclose(a[k],active[k],atol=1e-7,rtol=0,err_msg=k)
    print('PATTERN_REAR_REGRESSION '+json.dumps({k:float(np.nanmax(np.abs(a[k]-active[k]))) for k in a}))
    from run_pattern_study import evaluate_pattern
    sys.path.insert(0,str(ROOT/'tools'))
    from audit_pattern_study import check_reference
    from audit_tracking_results import Check
    metrics['pattern_metrics']=evaluate_pattern(active,c,SHOTS['rear'])
    check=Check();check_reference(active,events,metrics,c,SHOTS['rear'].to_dict(),check);assert not check.errors
    events[0]['solver']['pattern_reference']['velocity'][0][1]+=.1
    corrupted=Check();check_reference(active,events,metrics,c,SHOTS['rear'].to_dict(),corrupted);assert corrupted.errors


def test_cold_retry_and_repeat_calls_use_absolute_timestamps(monkeypatch):
    c=controller_for(cfg(),SHOTS['smooth']);captures=[]
    def solve_once(self,state,prediction,attitude_rpy=None,**kw):
        captures.append((self.opti.value(self.pattern_refp).copy(),self.opti.value(self.pattern_refv).copy()))
        if len(captures)==1:raise SolveFailure(dict(reason='scripted',return_status='Maximum_Iterations_Exceeded',accepted=False,solve_ms=1))
        return ControlSolution(np.zeros(4),np.zeros((13,21)),dict(accepted=True,solve_ms=1))
    monkeypatch.setattr(TrackingMPCController,'_solve_once',solve_once)
    state=DroneState(np.array([-12,0,6.3457]),np.array([4.,0,0]),0)
    def forecast(start):return tuple(CarState(t,np.array([4*t,0,0]),np.array([4.,0,0]),0) for t in start+.1*np.arange(21))
    c.solve(state,forecast(7.));np.testing.assert_array_equal(captures[0],captures[1])
    c.solve(state,forecast(11.));assert not np.array_equal(captures[1][0],captures[2][0])
