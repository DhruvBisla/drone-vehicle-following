import copy, json, sys
from pathlib import Path
import numpy as np
import pytest
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'));sys.path.insert(0,str(ROOT/'tools'))
from run_forecast_transfer import analytic_derivatives,make_channel,ROUTES,MODES
from run_pattern_study import case_config,controller_for,evaluate_pattern,ShotSchedule
from drone_following.scenarios import car_trajectory
from drone_following.state import CarState
import forecast_execution as new
import run_application_alignment as old
from audit_forecast_transfer import audit_forecast_and_reference
from audit_tracking_results import Check


def config(route):
    cfg=json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text())
    return case_config(cfg,route,ShotSchedule())


@pytest.mark.parametrize('route',ROUTES)
def test_offline_analytic_rates_and_acceleration(route):
    t=np.arange(10001)*.002;c,a,w,alpha=analytic_derivatives(route,t)
    np.testing.assert_allclose(np.gradient(c[:,3:6],.002,axis=0)[2:-2],a[2:-2],atol=4e-7)
    np.testing.assert_allclose(np.gradient(np.unwrap(c[:,6]),.002)[2:-2],w[2:-2],atol=3e-7)
    np.testing.assert_allclose(np.gradient(w,.002)[2:-2],alpha[2:-2],atol=4e-7)
    assert w.min()<0<w.max() and alpha.max()>0


@pytest.mark.parametrize('route',ROUTES)
def test_new_current_cv_preserves_original_short_execution(route):
    cfg=config(route);cfg['duration_s']=.2;shot=ShotSchedule()
    a=old.simulate(cfg,'current_state_cv',0,controller_for(cfg,shot))[2]
    b=new.simulate(cfg,'current_state_cv',0,controller_for(cfg,shot),forecast_channel=make_channel('current_cv',cfg))[2]
    for key in a:np.testing.assert_array_equal(a[key],b[key],err_msg=key)


@pytest.mark.parametrize('route',ROUTES)
@pytest.mark.parametrize('mode',MODES)
def test_transfer_audit_and_corruption(route,mode):
    cfg=config(route);cfg.update(duration_s=.3,horizon=4);shot=ShotSchedule()
    m,events,arrays,comm=new.simulate(cfg,'current_state_cv',0,controller_for(cfg,shot),forecast_channel=make_channel(mode,cfg))
    assert m['completed'];evaluate_pattern(arrays,cfg,shot)
    check=Check();audit_forecast_and_reference(arrays,events,comm,cfg,mode,shot.to_dict(),check);assert not check.errors
    altered=copy.deepcopy(events);altered[1]['frozen_car_forecast'][2][0]+=.1
    check=Check();audit_forecast_and_reference(arrays,altered,comm,cfg,mode,shot.to_dict(),check);assert check.errors


@pytest.mark.parametrize('route',ROUTES)
def test_causal_channels_have_same_received_prefix_and_bootstrap(route):
    cfg=config(route);car=car_trajectory(3,.1,route)
    cv=make_channel('current_cv',cfg);ctrv=make_channel('causal_ctrv',cfg)
    for k,row in enumerate(car):
        state=CarState(k*.1,row[:3],row[3:6],row[6]);a,da=cv.predict(k,state);b,db=ctrv.predict(k,state)
        for key in ['received_count','source_timestamp_s','received_at_s','age_s','delay_steps','publish_every_steps','drop_probability']:
            assert da[key]==db[key]
        if k==0:np.testing.assert_array_equal([s.position for s in a],[s.position for s in b])
