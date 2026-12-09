import copy,json,sys
from pathlib import Path
import casadi as ca
import numpy as np
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'));sys.path.insert(0,str(ROOT/'tools'))
from run_forecast_delay import controller_for,make_channel
from run_pattern_study import controller_for as original_controller,ShotSchedule,case_config,evaluate_pattern
from run_forecast_transfer import ROUTES,MODES
from forecast_execution import simulate
from audit_forecast_delay import check_timing,check_pattern_refs
from audit_schedule_blocking import check_blocks
from audit_tracking_results import Check
from run_application_alignment import align_warm_memory,shift_columns
import drone_following.tracking_mpc as tracking


def config(route='smooth_lane_change'):
    cfg=json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text());cfg=case_config(cfg,route,ShotSchedule());cfg['duration_s']=.8
    return cfg


@pytest.mark.parametrize('block',[1,2])
def test_combined_graph_is_exact_composition(block):
    cfg=config();composed=controller_for(cfg,block);manual=original_controller(cfg,ShotSchedule())
    if block==2:
        for k in range(0,cfg['horizon'],2):manual.opti.subject_to(manual.U[:,k+1]==manual.U[:,k])
    assert composed.opti.ng==manual.opti.ng and composed.opti.np==manual.opti.np
    rng=np.random.default_rng(42);x=rng.normal(size=manual.opti.nx);p=rng.normal(size=manual.opti.np)
    values=[]
    for c in [composed,manual]:
        f=ca.Function('value',[c.opti.x,c.opti.p],[c.opti.f,c.opti.g]);values.append(f(x,p))
    for a,b in zip(*values):np.testing.assert_array_equal(a,b)
    assert composed.input_blocks==[(k,k+block) for k in range(0,20,block)]


@pytest.mark.parametrize('mode',MODES)
def test_extended_forecast_keeps_message_history_and_prefix(mode):
    from drone_following.scenarios import car_trajectory
    from drone_following.state import CarState
    cfg=config('speed_weave');a=make_channel(mode,cfg,0);b=make_channel(mode,cfg,2)
    for k,row in enumerate(car_trajectory(8,.1,'speed_weave')):
        state=CarState(k*.1,row[:3],row[3:6],row[6]);pa,da=a.predict(k,state);pb,db=b.predict(k,state)
        # The transmitted forecast legitimately grows20→22 stages; packet
        # arrival/source history stays fixed, while its end timestamp changes.
        metadata={'prediction_steps','packet_prediction_end_s'} if mode=='causal_ctrv' else set()
        assert {k:v for k,v in da.items() if k not in metadata}=={k:v for k,v in db.items() if k not in metadata}
        if metadata:
            assert da['prediction_steps']==20 and db['prediction_steps']==22
            assert abs(db['packet_prediction_end_s']-da['packet_prediction_end_s']-.2)<1e-12
        np.testing.assert_array_equal([np.r_[s.position,s.velocity,s.yaw] for s in pa],[np.r_[s.position,s.velocity,s.yaw] for s in pb[:21]])


def test_block_one_preserves_pattern_short_arrays_bitwise():
    cfg=config();cfg['duration_s']=.2
    a=simulate(cfg,'current_state_cv',0,original_controller(cfg,ShotSchedule()))[2]
    b=simulate(cfg,'current_state_cv',0,controller_for(cfg,1))[2]
    for key in a:np.testing.assert_array_equal(a[key],b[key],err_msg=key)


@pytest.mark.parametrize('route',ROUTES)
@pytest.mark.parametrize('mode',MODES)
def test_delay_pattern_forecast_blocks_and_corruption(route,mode):
    cfg=config(route);controller=controller_for(cfg)
    m,events,a,comm=simulate(cfg,'current_state_cv',2,controller,'B',forecast_channel=make_channel(mode,cfg));assert m['completed']
    evaluate_pattern(a,cfg,ShotSchedule());check=Check()
    check_timing(a,events,comm,cfg,2,mode,'B',check);check_pattern_refs(a,events,cfg,check);check_blocks(a,events,2,cfg,check)
    assert not check.errors
    assert len(events)==3 and len(comm)==8
    np.testing.assert_array_equal(a['apply_steps'],[2,4,6]);np.testing.assert_array_equal(a['inputs'][:2],np.zeros((2,4)))
    assert np.array(events[0]['frozen_car_forecast']).shape==(23,7)
    # A plan replaced with a later packet would be noncausal at submission.
    corrupted=copy.deepcopy(events);corrupted[0]['frozen_car_forecast']=corrupted[1]['frozen_car_forecast']
    bad=Check();check_timing(a,corrupted,comm,cfg,2,mode,'B',bad);assert bad.errors
    align_warm_memory(controller,2);warm=shift_columns(controller.previous[1],1)
    for start,stop in controller.input_blocks:np.testing.assert_allclose(warm[:,start:stop],np.repeat(warm[:,start:start+1],2,axis=1),atol=cfg['constraint_tolerance'],rtol=0)


def test_combined_full_residual_gate_includes_new_equalities(monkeypatch):
    cfg=config();cfg['duration_s']=.4;c=controller_for(cfg);original=tracking.validate_solution;calls=[]
    def gate(states,inputs,slacks,g,lo,hi,success,tolerance):
        calls.append(True);assert len(g)==c.opti.ng
        np.testing.assert_allclose(g[-40:],0,atol=tolerance,rtol=0)
        corrupted=g.copy();corrupted[-1]=1
        with pytest.raises(ValueError):original(states,inputs,slacks,corrupted,lo,hi,success,tolerance)
        return original(states,inputs,slacks,g,lo,hi,success,tolerance)
    monkeypatch.setattr(tracking,'validate_solution',gate)
    m,*_=simulate(cfg,'current_state_cv',2,c,'B',forecast_channel=make_channel('causal_ctrv',cfg))
    assert m['completed'] and calls
