import importlib.util
from pathlib import Path
import numpy as np
import pytest
from drone_following.inner_loop_model import make_inner_loop_step


def test_zero_smoothing_preserves_archived_predictor_bitwise():
    old=Path(__file__).resolve().parents[1]/'results/cold-restart-matrix-20261208/source_snapshot/src/drone_following/inner_loop_model.py'
    spec=importlib.util.spec_from_file_location('archived_hard_predictor',old);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
    oldf=m.make_inner_loop_step();newf=make_inner_loop_step()
    x=np.array([0,0,10,3,1,-.2,.4,.2,-.15,.2,-.1,.8,.7]);u=np.array([2,-1,.3,1.5])
    for _ in range(20):
        expected=np.asarray(oldf(x,u));actual=np.asarray(newf(x,u));np.testing.assert_array_equal(actual,expected);x=actual.ravel()


@pytest.mark.parametrize('value',[-1,float('nan'),float('inf'),True,None])
def test_bad_smoothing_rejected(value):
    with pytest.raises(ValueError):make_inner_loop_step(torque_smoothing_Nm=value)


def test_nonzero_smoothing_is_finite_and_retains_hover():
    f=make_inner_loop_step(torque_smoothing_Nm=.001)
    x=np.zeros(13);x[2]=8
    np.testing.assert_allclose(np.asarray(f(x,np.zeros(4))).ravel(),x,atol=1e-14)
    x[9:12]=[2,-2,2];x[12]=1
    assert np.isfinite(np.asarray(f(x,[3,2,0,-2]))).all()
