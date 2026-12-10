import numpy as np
import pytest

from drone_following.forecast import TargetPredictor, constant_turn_rate
from drone_following.state import CarState


def test_cv_limit_and_analytic_circle():
    state = CarState(2., [0, 0, 0], [4, 0, 0], 0.)
    for rate in (0., 1e-12):
        prediction = constant_turn_rate(state, rate, 20, .1)
        np.testing.assert_allclose(prediction.positions[:, 0], 4*np.arange(21)*.1, atol=1e-11)
        np.testing.assert_allclose(prediction.positions[:, 1:], 0., atol=1e-10)
    rate = .2
    prediction = constant_turn_rate(state, rate, 20, .1)
    angle = rate*np.arange(21)*.1
    np.testing.assert_allclose(prediction.positions[:, 0], 20*np.sin(angle))
    np.testing.assert_allclose(prediction.positions[:, 1], 20*(1-np.cos(angle)), atol=1e-14)
    np.testing.assert_allclose(prediction.times, 2+np.arange(21)*.1)


def test_causal_bootstrap_heading_wrap_and_observation_contract():
    predictor = TargetPredictor(3, .1)
    first = CarState(0., [0, 0, 0], [-4, 0, 0], np.pi-.01)
    second = CarState(.1, [-.4, 0, 0], [-4, 0, 0], -np.pi+.01)
    forecast = predictor.predict(first)
    assert forecast.yaw_rate == 0.
    expected = forecast.positions.copy()
    newer = predictor.predict(second)
    assert newer.yaw_rate == pytest.approx(.2)
    np.testing.assert_array_equal(forecast.positions, expected)
    assert not forecast.positions.flags.writeable
    with pytest.raises(ValueError, match='increasing'):
        predictor.predict(second)
