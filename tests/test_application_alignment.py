"""Causality, committed controls, physical plan origins and uniform warm shifts."""
import json
from pathlib import Path
import sys
import numpy as np
import pytest
from drone_following.controller import ControlSolution, SolveFailure
from drone_following.inner_loop_model import make_inner_loop_step
from drone_following.scenarios import car_trajectory
from drone_following.state import CarState

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from run_application_alignment import simulate, align_warm_memory, shift_columns
import run_tracking_experiment as base


def config():
    c=json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text())
    c.update(duration_s=.8,horizon=4)
    return c


class SpyController:
    def __init__(self,fail_at=None):
        self.calls=[];self.fail_at=fail_at;self.last_action=np.zeros(4)
        self.previous=None;self.previous_region=None;self.previous_outer=None;self.previous_braking=None
        self.step=make_inner_loop_step(torque_smoothing_Nm=.001)

    def solve(self,state,prediction,**feedback):
        initial=np.r_[state.position,state.velocity,state.yaw,np.array(feedback['attitude_rpy'])[:2],
                      feedback['body_angular_velocity'],feedback['yaw_reference']]
        call=len(self.calls)
        self.calls.append(dict(initial=initial.copy(),last_action=self.last_action.copy(),
                               timestamps=[s.timestamp for s in prediction]))
        if call==self.fail_at:
            self.last_action=np.full(4,99.)  # Even a failing candidate cannot leak into physical memory.
            raise SolveFailure(dict(reason='scripted rejection',accepted=False,solve_ms=1.))
        action=np.array([.2*(call+1),0.,0.,.1]);n=len(prediction)-1
        U=np.tile(action[:,None],(1,n));U[0]+=np.arange(n)*.1
        X=np.empty((13,n+1));X[:,0]=initial
        for j in range(n):X[:,j+1]=np.asarray(self.step(X[:,j],U[:,j])).ravel()
        self.previous=(X.copy(),U.copy(),np.zeros((3,n)))
        self.previous_region=np.zeros((6,n));self.previous_outer=np.zeros((6,n))
        self.last_action=action.copy()
        return ControlSolution(action,X,dict(accepted=True,solve_ms=1.,prediction_inputs=U.tolist()))


@pytest.mark.parametrize('arm',['B','C','D'])
@pytest.mark.parametrize('delay',[0,1,2,3])
def test_application_cadence_frozen_feedback_and_message_history(arm,delay):
    cfg=config();controller=SpyController()
    m,events,a,comm=simulate(cfg,'delayed_state_cv',delay,controller,arm)
    expected_apply=list(range(delay,8,max(1,delay)))
    np.testing.assert_array_equal(a['apply_steps'],expected_apply)
    assert m['completed'] and len(a['inputs'])==8
    expected_submit=expected_apply if arm=='C' else [k-delay for k in expected_apply]
    assert [e['step'] for e in events]==expected_submit
    truth=car_trajectory(20,.1,'team_route');channel=base.information_prediction('delayed_state_cv',cfg['horizon'],.1,cfg['communication'])
    for k,row in enumerate(comm):
        car=truth[k];_,expected=channel.predict(k,CarState(k*.1,car[:3],car[3:6],car[6]))
        assert row==expected  # Enlarging the forecast never changes delivery/RNG history.
    for i,(e,call) in enumerate(zip(events,controller.calls)):
        start=e['step'];ready=expected_apply[i]
        origin=ready if arm=='B' else start
        assert e['plan_origin_step']==origin
        np.testing.assert_allclose(call['timestamps'],(origin+np.arange(5))*.1,atol=1e-14,rtol=0)
        actual=np.r_[a['drone'][start],a['euler_rpy_rad'][start,:2],a['angular_velocity_body_rad_s'][start],a['yaw_reference_rad'][start]]
        wait=np.array(e['waiting_prediction_state13'])
        np.testing.assert_array_equal(wait[0],actual)
        np.testing.assert_array_equal(call['initial'],wait[-1] if arm=='B' else actual)
        preceding=[p for p in events[:i] if p['applied_step']<=start]
        held=np.array(preceding[-1]['action']) if preceding else np.zeros(4)
        np.testing.assert_array_equal(e['held_input'],held)
        np.testing.assert_array_equal(call['last_action'],held)
        np.testing.assert_allclose(wait[-1,12],actual[12]+held[3]*(ready-start)*.1,atol=1e-14,rtol=0)
        if i:
            assert e['warm_total_shift_stages']==origin-events[i-1]['plan_origin_step']
            assert e['warm_pre_shift_stages']==e['warm_total_shift_stages']-1
        else:assert e['warm_total_shift_stages'] is None
    np.testing.assert_array_equal(controller.last_action,a['inputs'][-1])


@pytest.mark.parametrize('stages',[1,2,3,30])
def test_all_warm_arrays_shift_to_absolute_plan_time_with_terminal_padding(stages):
    c=SpyController()
    c.previous=tuple(np.arange(rows*columns).reshape(rows,columns) for rows,columns in [(13,5),(4,4),(3,4)])
    c.previous_region=np.arange(24).reshape(6,4);c.previous_outer=c.previous_region+30;c.previous_braking=np.arange(4).reshape(1,4)
    originals=[x.copy() for x in (*c.previous,c.previous_region,c.previous_outer,c.previous_braking)]
    align_warm_memory(c,stages)
    for before,after in zip(originals,(*c.previous,c.previous_region,c.previous_outer,c.previous_braking)):
        np.testing.assert_array_equal(shift_columns(after,1),shift_columns(before,stages))


def test_rejection_restores_executed_input_and_retains_waiting_trajectory():
    c=SpyController(fail_at=1);m,e,a,_=simulate(config(),'current_state_cv',2,c,'B')
    assert m['executed_steps']==4 and not m['completed']
    assert e[-1]['applied_step'] is None and e[-1]['ready_step']==4
    np.testing.assert_array_equal(c.last_action,a['inputs'][-1])
    assert not np.any(a['inputs']==99.)
    assert len(e[-1]['waiting_prediction_state13'])==11


def test_zero_delay_arms_have_identical_physical_and_optimization_arrays():
    records=[simulate(config(),'current_state_cv',0,SpyController(),arm)[2] for arm in ['B','C','D']]
    for key in records[0]:
        for other in records[1:]:np.testing.assert_array_equal(records[0][key],other[key],err_msg=key)


def test_physics_rate_state_capture_includes_body_rate_and_reference_memory():
    sys.path.insert(0,str(ROOT/'tools'))
    from audit_actual_margins import replay_margins
    from audit_tracking_results import Check
    cfg=config();_,_,a,_=simulate(cfg,'current_state_cv',2,SpyController(),'B')
    values=[];check=Check();report=replay_margins(a,cfg,check,state13_samples=values)
    assert not check.errors
    fine=np.asarray(values);assert fine.shape==(401,13)
    np.testing.assert_allclose(fine[::50,9:12],a['angular_velocity_body_rad_s'],atol=1e-12,rtol=0)
    np.testing.assert_allclose(fine[::50,12],a['yaw_reference_rad'],atol=1e-12,rtol=0)


@pytest.mark.parametrize('arm',['B','C','D'])
def test_independent_timing_audit_accepts_valid_schedule_and_rejection(arm):
    sys.path.insert(0,str(ROOT/'tools'))
    from audit_application_alignment import check_timing
    from audit_tracking_results import Check
    for fail in [None,1]:
        cfg=config();_,events,arrays,comm=simulate(cfg,'delayed_state_cv',3,SpyController(fail),arm)
        check=Check();check_timing(arrays,events,comm,cfg,3,'delayed_state_cv',arm,check)
        assert not check.errors


@pytest.mark.parametrize('corruption', ['forecast','yaw_reference','omega','slew','warm','early_apply','packet'])
def test_independent_timing_audit_rejects_corrupted_causal_evidence(corruption):
    sys.path.insert(0,str(ROOT/'tools'))
    from audit_application_alignment import check_timing
    from audit_tracking_results import Check
    cfg=config();_,events,arrays,comm=simulate(cfg,'delayed_state_cv',2,SpyController(),'B')
    if corruption=='forecast':events[0]['frozen_car_forecast'][2][0]+=1
    elif corruption=='yaw_reference':events[0]['optimization_initial_state13'][12]+=.1
    elif corruption=='omega':events[0]['optimization_initial_state13'][9]+=.1
    elif corruption=='slew':events[1]['slew_reference_input'][0]+=1
    elif corruption=='warm':events[1]['warm_pre_shift_stages']+=1
    elif corruption=='early_apply':events[0]['applied_step']-=1
    elif corruption=='packet':comm[1]['age_s']+=.1
    check=Check();check_timing(arrays,events,comm,cfg,2,'delayed_state_cv','B',check)
    assert check.errors,corruption
