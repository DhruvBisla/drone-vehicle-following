import copy,json,sys
from pathlib import Path
import casadi as ca
import numpy as np
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'));sys.path.insert(0,str(ROOT/'tools'))
from run_set_delay import controller_for,MODES
from run_set_objective_study import controller_for as original_controller
from run_pattern_study import ShotSchedule,case_config
from run_turning_diagnosis import causal_channel
from forecast_execution import simulate
from audit_forecast_delay import check_timing
from audit_set_delay import check_relative_refs
from audit_set_objective import audit_costs_and_stage_slacks
from audit_schedule_blocking import check_blocks
from audit_tracking_results import Check
from run_application_alignment import align_warm_memory,shift_columns
import drone_following.tracking_mpc as tracking
from drone_following.relative_velocity_schedule_mpc import RelativeVelocityScheduleMPCController


def config(route='smooth_lane_change'):
    c=json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text());c=case_config(c,route,ShotSchedule());c['duration_s']=.8;return c


@pytest.mark.parametrize('mode',MODES)
@pytest.mark.parametrize('block',[1,2])
def test_cooperative_graph_and_objective_exact(mode,block):
    cfg=config();a=controller_for(cfg,mode,block);b=original_controller(cfg,mode)
    if block==2:
        for k in range(0,20,2):b.opti.subject_to(b.U[:,k+1]==b.U[:,k])
    assert a.opti.ng==b.opti.ng and a.opti.np==b.opti.np and a.opti.nx==b.opti.nx
    rng=np.random.default_rng(7);x=rng.normal(size=a.opti.nx);p=rng.normal(size=a.opti.np);values=[]
    for c in [a,b]:values.append(ca.Function('values',[c.opti.x,c.opti.p],[c.opti.f,c.opti.g])(x,p))
    for first,second in zip(*values):np.testing.assert_array_equal(first,second)
    assert a.input_blocks[-1]==(20-block,20)


@pytest.mark.parametrize('enabled',[False,True])
@pytest.mark.parametrize('mode',MODES)
def test_q1_active_and_disabled_array_regression(mode,enabled):
    cfg=config();cfg['duration_s']=.2;a=original_controller(cfg,mode,enabled)
    s=dict(cfg['tracking_mpc'],**cfg['framing_mpc']);s.update(visibility_target='box',following_objective='region');s['weights']=dict(s['weights'],image_area=float(mode=='region_area'))
    b=RelativeVelocityScheduleMPCController(cfg['horizon'],cfg['dt'],cfg['constraint_tolerance'],relative_velocity_regularizer=enabled,input_block_steps=1,**s)
    results=[simulate(cfg,'current_state_cv',0,c,forecast_channel=causal_channel(20,.1))[2] for c in [a,b]]
    for k in results[0]:np.testing.assert_array_equal(results[0][k],results[1][k],err_msg=k)


@pytest.mark.parametrize('route',['smooth_lane_change','speed_weave'])
@pytest.mark.parametrize('mode',MODES)
def test_delayed_relative_objective_blocks_and_causality(route,mode):
    cfg=config(route);c=controller_for(cfg,mode);m,e,a,comm=simulate(cfg,'current_state_cv',2,c,'B',forecast_channel=causal_channel(22,.1));assert m['completed']
    a['selected_bearing_rad']=np.arctan2(a['framing_relative_position'][:,1],-a['framing_relative_position'][:,0]);check=Check()
    check_timing(a,e,comm,cfg,2,'causal_ctrv','B',check);check_relative_refs(a,e,cfg,check);check_blocks(a,e,2,cfg,check);audit_costs_and_stage_slacks(a,e,cfg,mode,check);assert not check.errors
    np.testing.assert_array_equal(a['apply_steps'],[2,4,6]);np.testing.assert_array_equal(a['inputs'][:2],np.zeros((2,4)))
    assert len(e)==3 and len(comm)==8 and np.asarray(e[0]['frozen_car_forecast']).shape==(23,7)
    assert np.all(np.asarray(e[0]['solver']['relative_forecast_yaw_rate_rad_s'])==0)
    assert np.any(np.asarray(e[1]['solver']['relative_forecast_yaw_rate_rad_s'])!=0)
    altered=copy.deepcopy(e);altered[0]['frozen_car_forecast']=e[1]['frozen_car_forecast'];bad=Check();check_timing(a,altered,comm,cfg,2,'causal_ctrv','B',bad);assert bad.errors
    altered=copy.deepcopy(e);altered[1]['solver']['relative_velocity_times_s'][-1]+=.1;bad=Check();check_relative_refs(a,altered,cfg,bad);assert bad.errors
    align_warm_memory(c,2);warm=shift_columns(c.previous[1],1)
    for start,stop in c.input_blocks:np.testing.assert_allclose(warm[:,start:stop],np.repeat(warm[:,start:start+1],2,axis=1),atol=cfg['constraint_tolerance'])


@pytest.mark.parametrize('mode',MODES)
def test_complete_gate_retains_new_block_constraints(mode,monkeypatch):
    cfg=config();cfg['duration_s']=.4;c=controller_for(cfg,mode);original=tracking.validate_solution;calls=[]
    def gate(states,inputs,slacks,g,lo,hi,success,tolerance):
        calls.append(True);assert len(g)==c.opti.ng;np.testing.assert_allclose(g[-40:],0,atol=tolerance,rtol=0)
        bad=g.copy();bad[-1]=1
        with pytest.raises(ValueError):original(states,inputs,slacks,bad,lo,hi,success,tolerance)
        return original(states,inputs,slacks,g,lo,hi,success,tolerance)
    monkeypatch.setattr(tracking,'validate_solution',gate)
    m,*_=simulate(cfg,'current_state_cv',2,c,'B',forecast_channel=causal_channel(22,.1));assert m['completed'] and calls
