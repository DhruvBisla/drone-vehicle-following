"""Input schedule, truncated tails, default regression and full residual gate."""
import json,sys
from pathlib import Path
import casadi as ca
import numpy as np
import pytest
from drone_following.schedule_mpc import ScheduleMPCController
from drone_following.tracking_mpc import TrackingMPCController
import drone_following.tracking_mpc as tracking
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'))
from run_schedule_blocking import controller_for
from run_application_alignment import simulate,align_warm_memory,shift_columns


def cfg():
    c=json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text())
    c.update(duration_s=1.2,controllers=['framing_region'],scenario='team_route')
    return c


@pytest.mark.parametrize('bad',[True,0,-1,1.5,21])
def test_block_size_validation(bad):
    with pytest.raises(ValueError):ScheduleMPCController(input_block_steps=bad)


def test_default_and_one_preserve_original_graph():
    controllers=[TrackingMPCController(),ScheduleMPCController(),ScheduleMPCController(input_block_steps=1)]
    rng=np.random.default_rng(9);o=controllers[0].opti
    x=rng.normal(size=o.nx);p=rng.normal(size=o.np);values=[]
    for c in controllers:
        o=c.opti;fn=ca.Function('values',[o.x,o.p],[o.f,o.g])
        values.append([np.asarray(v) for v in fn(x,p)])
    for vv in values[1:]:
        for a,b in zip(values[0],vv):np.testing.assert_array_equal(a,b)


@pytest.mark.parametrize('arm,delay',[('B',0),('C',0),('B',1),('C',1)])
def test_one_step_block_matches_original_short_trajectory_bitwise(arm,delay):
    c=cfg();c['duration_s']=.3
    original=simulate(c,'current_state_cv',delay,arm=arm)[2]
    new=simulate(c,'current_state_cv',delay,controller_for(c,1),arm)[2]
    for key in original:np.testing.assert_array_equal(original[key],new[key],err_msg=key)


@pytest.mark.parametrize('d',[2,3])
def test_blocked_solution_residual_gate_and_warm_tail(d,monkeypatch):
    c=cfg();controller=controller_for(c,d);parent=controller_for(c,1)
    extra=4*(20-len(controller.input_blocks));assert controller.opti.ng==parent.opti.ng+extra
    assert controller.input_blocks[-1]==(18,20)
    original=tracking.validate_solution;calls=[]
    def gate(states,inputs,slacks,g,lo,hi,success,tolerance):
        calls.append(True);assert len(g)==controller.opti.ng
        np.testing.assert_allclose(g[-extra:],0,atol=tolerance,rtol=0)
        # A new block equality violation must reject even an otherwise valid candidate.
        corrupted=g.copy();corrupted[-1]=1.
        with pytest.raises(ValueError):original(states,inputs,slacks,corrupted,lo,hi,success,tolerance)
        return original(states,inputs,slacks,g,lo,hi,success,tolerance)
    monkeypatch.setattr(tracking,'validate_solution',gate)
    m,events,a,_=simulate(c,'current_state_cv',d,controller,'B')
    assert m['completed'] and calls
    for U in a['control_predictions']:
        for start,stop in controller.input_blocks:np.testing.assert_allclose(U[:,start:stop],np.repeat(U[:,start:start+1],stop-start,axis=1),atol=c['constraint_tolerance'],rtol=0)
    # A whole-block shift plus terminal repeats preserves equalities, including
    # the short d=3 terminal block. No projection or hidden warm intervention.
    align_warm_memory(controller,d)
    shifted=shift_columns(controller.previous[1],1)
    for start,stop in controller.input_blocks:np.testing.assert_allclose(shifted[:,start:stop],np.repeat(shifted[:,start:start+1],stop-start,axis=1),atol=c['constraint_tolerance'],rtol=0)
    for e in events:
        assert e['planned_first_block_input_spread']<c['constraint_tolerance']
        assert max(abs(np.array(e['hold_vs_plan_state13_difference'])))<10*c['constraint_tolerance']
    sys.path.insert(0,str(ROOT/'tools'))
    from audit_schedule_blocking import check_blocks
    from audit_tracking_results import Check
    check=Check();check_blocks(a,events,d,c,check);assert not check.errors
    corrupted={k:v.copy() for k,v in a.items()};corrupted['control_predictions'][0,3,1]+=.2
    bad=Check();check_blocks(corrupted,events,d,c,bad);assert bad.errors
