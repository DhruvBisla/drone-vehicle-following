import numpy as np
import pytest
from drone_following.controller import SolveFailure
from test_inner_loop_controller import controller, prediction
from drone_following.state import DroneState


def test_retry_preserves_executed_input_and_validates_real_solution(monkeypatch):
    c=controller(); c.cold_restart_on_failure=True
    c.last_action=np.array([.1, .2, .3, .05]); prior=c.last_action.copy()
    c.previous=(np.ones((13,4)),np.ones((4,3)),np.ones((3,3)))
    once=c._solve_once; calls=[]
    def wrapped(*a,**kw):
        calls.append(1)
        np.testing.assert_array_equal(c.last_action,prior)
        if len(calls)==1: raise SolveFailure({'reason':'injected primary failure','accepted':False})
        assert c.previous is None
        return once(*a,**kw)
    monkeypatch.setattr(c,'_solve_once',wrapped)
    result=c.solve(DroneState([-12.,0.,6.34569],[4.,0.,0.],0.),prediction(),body_angular_velocity=[0,0,0],yaw_reference=0.)
    assert len(calls)==2 and result.diagnostics['accepted']
    assert result.diagnostics['recovery']['primary_failure']['reason']=='injected primary failure'
    assert result.diagnostics['max_constraint_residual']<=c.tolerance


@pytest.mark.parametrize('enabled,expected_calls',[(False,1),(True,2)])
def test_failed_retry_keeps_last_accepted_memory(monkeypatch,enabled,expected_calls):
    c=controller(); c.cold_restart_on_failure=enabled
    c.previous=(np.ones((13,4)),np.ones((4,3)),np.ones((3,3)))
    original=c.previous; action=c.last_action.copy(); calls=[]
    def fail(*a,**kw):
        calls.append(1);raise SolveFailure({'reason':'no accepted solution','accepted':False})
    monkeypatch.setattr(c,'_solve_once',fail)
    with pytest.raises(SolveFailure):c.solve(None,None)
    assert len(calls)==expected_calls and c.previous is original
    np.testing.assert_array_equal(c.last_action,action)


@pytest.mark.parametrize('status',['NonIpopt_Exception_Thrown','User_Requested_Stop'])
def test_external_stop_is_never_retried(monkeypatch,status):
    c=controller();c.cold_restart_on_failure=True;calls=[]
    def stop(*a,**kw):
        calls.append(1);raise SolveFailure({'reason':'external stop','return_status':status})
    monkeypatch.setattr(c,'_solve_once',stop)
    with pytest.raises(SolveFailure):c.solve(None,None)
    assert len(calls)==1
