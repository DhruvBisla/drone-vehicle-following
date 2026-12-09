import ast,copy,inspect,json,sys
from pathlib import Path
import numpy as np
import pytest
from drone_following.state import CarState
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'))
import forecast_execution as new
import run_application_alignment as old
from run_pattern_study import controller_for,SHOTS,case_config
from run_turning_diagnosis import causal_channel,OracleChannel


def test_execution_ast_diff_is_only_channel_injection():
    a=ast.parse(inspect.getsource(old.simulate)).body[0];b=ast.parse(inspect.getsource(new.simulate)).body[0]
    assert b.args.args[-1].arg=='forecast_channel';b.args.args.pop();b.args.defaults.pop()
    a_channel=next(n for n in a.body if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id=='channel')
    b_channel=next(n for n in b.body if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id=='channel')
    assert isinstance(b_channel.value,ast.IfExp);assert ast.dump(b_channel.value.orelse)==ast.dump(a_channel.value)
    b_channel.value=copy.deepcopy(a_channel.value)
    assert ast.dump(a)==ast.dump(b)


@pytest.mark.parametrize('shot',['rear','left','right'])
def test_cv_execution_adapter_preserves_original_arrays(shot):
    cfg=json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text());cfg=case_config(cfg,'constant_radius_turn',SHOTS[shot]);cfg['duration_s']=.2
    a=old.simulate(cfg,'current_state_cv',0,controller_for(cfg,SHOTS[shot]))[2]
    b=new.simulate(cfg,'current_state_cv',0,controller_for(cfg,SHOTS[shot]))[2]
    for key in a:np.testing.assert_array_equal(a[key],b[key],err_msg=key)


def test_causal_ctrv_bootstrap_and_wrapped_heading_history():
    c=causal_channel(20,.1);state=CarState(0,[0,0,0],[-4,0,0],np.pi-.01)
    first,d=c.predict(0,state);assert d['source_estimated_yaw_rate_rad_s']==0
    np.testing.assert_allclose(first[-1].position,[-8,0,0]);assert first[-1].yaw==state.yaw
    second,d=c.predict(1,CarState(.1,[-.4,0,0],[-4,0,0],-np.pi+.01))
    assert abs(d['source_estimated_yaw_rate_rad_s']-.2)<1e-12
    assert d['received_count']==2 and d['pending_count']==0 and d['age_s']==0
    assert all(abs(s.timestamp-(.1+j*.1))<1e-12 for j,s in enumerate(second))


def test_forecast_depends_only_on_received_history_not_future_route():
    # Two physically different possible futures are intentionally not supplied
    # to either channel; identical received prefixes must give identical plans.
    a=causal_channel(20,.1);b=causal_channel(20,.1)
    for k in range(4):
        state=CarState(.1*k,[.4*k,0,0],[4,0,0],.01*k)
        pa,da=a.predict(k,state);pb,db=b.predict(k,state)
        assert da==db
        np.testing.assert_array_equal([s.position for s in pa],[s.position for s in pb])
    # A subsequently changed observation can only alter later predictions.
    old_prefix=np.array([s.position for s in pa]);a.predict(4,CarState(.4,[1.6,0,0],[4,0,0],-.3))
    np.testing.assert_array_equal([s.position for s in pa],old_prefix)


def test_oracle_is_explicit_and_checks_current_route_alignment():
    truth=np.array([[0,0,0,4,0,0,0],[.4,0,0,4,0,0,0],[.8,.1,0,4,1,0,.2]])
    c=OracleChannel(truth,2,.1);pred,d=c.predict(0,CarState(0,truth[0,:3],truth[0,3:6],0))
    assert d['oracle'];np.testing.assert_array_equal(pred[-1].position,truth[-1,:3])
    with pytest.raises(ValueError):c.predict(1,CarState(.1,[9,0,0],[4,0,0],0))


@pytest.mark.parametrize('mode',['oracle','causal_ctrv'])
def test_independent_forecast_reference_audit_and_corruption(mode):
    from drone_following.scenarios import car_trajectory
    from run_pattern_study import evaluate_pattern
    sys.path.insert(0,str(ROOT/'tools'))
    from audit_turning_diagnosis import audit_forecast_and_reference
    from audit_tracking_results import Check
    cfg=json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text());cfg=case_config(cfg,'constant_radius_turn',SHOTS['rear']);cfg.update(duration_s=.3,horizon=4)
    truth=car_trajectory(8,.1,cfg['scenario']);channel=OracleChannel(truth,4,.1) if mode=='oracle' else causal_channel(4,.1)
    m,events,a,comm=new.simulate(cfg,'current_state_cv',0,controller_for(cfg,SHOTS['rear']),forecast_channel=channel)
    assert m['completed'];evaluate_pattern(a,cfg,SHOTS['rear']);check=Check()
    audit_forecast_and_reference(a,events,comm,cfg,mode,SHOTS['rear'].to_dict(),check);assert not check.errors
    events[1]['solver']['pattern_reference']['velocity'][1][0]+=.5
    corrupted=Check();audit_forecast_and_reference(a,events,comm,cfg,mode,SHOTS['rear'].to_dict(),corrupted);assert corrupted.errors
