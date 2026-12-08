import json

import numpy as np
import pytest

from drone_following.communication import (
    V2VChannel, VehiclePacket, constant_turn_rate_prediction, sample_packet,
)
from drone_following.state import CarState


def straight(k, dt=.1, speed=3.):
    return CarState(k * dt, [speed * k * dt, 0, 0], [speed, 0, 0], 0.)


def test_delayed_packets_arrive_on_schedule_and_compensate_age():
    channel = V2VChannel('state_cv', 3, .1, delay_steps=2, publish_every_steps=2)
    expected_source_steps = [0, 0, 0, 0, 2, 2, 4]
    for k, source_step in enumerate(expected_source_steps):
        prediction, diagnostic = channel.predict(k, straight(k))
        assert diagnostic['source_timestamp_s'] == pytest.approx(source_step * .1)
        assert diagnostic['age_s'] == pytest.approx((k - source_step) * .1)
        np.testing.assert_allclose([s.timestamp for s in prediction], (k + np.arange(4)) * .1)
        np.testing.assert_allclose([s.position[0] for s in prediction], 3 * (k + np.arange(4)) * .1)
        assert diagnostic['bootstrap'] == (k == 0)
        json.dumps(diagnostic, allow_nan=False)


@pytest.mark.parametrize('mode', ['state_cv', 'shared_ctrv'])
def test_undelivered_observations_cannot_change_receiver_prediction(mode):
    a = V2VChannel(mode, 4, .1, delay_steps=3)
    b = V2VChannel(mode, 4, .1, delay_steps=3)
    for k in range(4):
        state_b = straight(0) if k == 0 else CarState(k * .1, [100+k, -80, 0], [7, 1, 0], .9)
        pa, da = a.predict(k, straight(k))
        pb, db = b.predict(k, state_b)
        np.testing.assert_array_equal([s.position for s in pa], [s.position for s in pb])
        np.testing.assert_array_equal([s.velocity for s in pa], [s.velocity for s in pb])
        assert da == db
    pa, _ = a.predict(4, straight(4))
    pb, _ = b.predict(4, CarState(.4, [104, -80, 0], [7, 1, 0], .9))
    assert not np.allclose(pa[0].position, pb[0].position)


def test_shared_ctrv_matches_circle_without_actual_future_input():
    speed, yaw_rate, dt = 4., .6, .1
    channel = V2VChannel('shared_ctrv', 5, dt)
    initial = CarState(0., [0, 0, 0], [speed, 0, 0], 0.)
    channel.predict(0, initial)
    angle = yaw_rate * dt
    measured = CarState(dt, [speed/yaw_rate*np.sin(angle), speed/yaw_rate*(1-np.cos(angle)), 0],
                        [speed*np.cos(angle), speed*np.sin(angle), 0], angle)
    prediction, diagnostic = channel.predict(1, measured)
    assert diagnostic['source_estimated_yaw_rate_rad_s'] == pytest.approx(yaw_rate)
    for state in prediction:
        angle = yaw_rate * state.timestamp
        np.testing.assert_allclose(state.position,
                                   [speed/yaw_rate*np.sin(angle), speed/yaw_rate*(1-np.cos(angle)), 0], atol=1e-12)
        assert state.yaw == pytest.approx(angle)


def test_ctrv_zero_and_small_turn_rate_have_stable_cv_limit():
    state = CarState(2., [1, 2, 3], [3, -2, .1], .4)
    for rate in [0., 1e-14, -1e-14]:
        prediction = constant_turn_rate_prediction(state, rate, 10, .1)
        np.testing.assert_allclose(prediction[-1].position, state.position + state.velocity, atol=1e-12)
        np.testing.assert_allclose(prediction[-1].velocity, state.velocity, atol=1e-12)


def test_loss_schedule_matches_modes_and_seed_and_holds_bootstrap():
    channels = [V2VChannel(mode, 2, .1, delay_steps=1, publish_every_steps=2,
                           drop_probability=.4, seed=17)
                for mode in ['state_cv', 'shared_ctrv', 'state_cv']]
    schedules = [[] for _ in channels]
    for k in range(30):
        for channel, schedule in zip(channels, schedules):
            _, d = channel.predict(k, straight(k))
            schedule.append((d['dropped_this_step'], d['source_timestamp_s']))
    assert schedules[0] == schedules[1] == schedules[2]
    assert any(drop for drop, _ in schedules[0])
    assert any(not drop for drop, _ in schedules[0][2::2])
    all_dropped = V2VChannel('state_cv', 2, .1, drop_probability=1.)
    for k in range(10):
        prediction, d = all_dropped.predict(k, straight(k))
        assert d['source_timestamp_s'] == 0.
        assert d['received_count'] == 1
        assert d['dropped_count'] == k
        assert prediction[0].position[0] == pytest.approx(.3*k)


def test_finite_trajectory_exhaustion_uses_its_last_velocity():
    channel = V2VChannel('shared_ctrv', 3, .1, prediction_steps=2, drop_probability=1.)
    for k in range(5):
        prediction, d = channel.predict(k, straight(k))
        assert d['horizon_extrapolated_samples'] == sum((k + j) > 2 for j in range(4))
        assert d['packet_prediction_end_s'] == pytest.approx(.2)
        np.testing.assert_allclose([s.position[0] for s in prediction], .3*(k + np.arange(4)))


def test_yaw_rate_and_interpolation_use_short_arc_across_wrap():
    channel = V2VChannel('shared_ctrv', 1, .1)
    channel.predict(0, CarState(0., [0,0,0], [-1,0,0], np.pi-.02))
    _, d = channel.predict(1, CarState(.1, [-.1,0,0], [-1,0,0], -np.pi+.02))
    assert d['source_estimated_yaw_rate_rad_s'] == pytest.approx(.4)
    a = CarState(0., [0,0,0], [1,0,0], np.pi-.1)
    b = CarState(1., [1,0,0], [0,1,0], -np.pi+.1)
    packet = VehiclePacket(a, (a,b))
    sampled, exhausted = sample_packet(packet, [.5, 1., 2.])
    assert sampled[0].yaw == pytest.approx(np.pi)
    np.testing.assert_allclose(sampled[0].position, [.5,0,0])
    np.testing.assert_allclose(sampled[0].velocity, [.5,.5,0])
    np.testing.assert_allclose(sampled[-1].position, [1,1,0])
    assert exhausted == 1


def test_packet_copies_source_and_prediction_arrays():
    source = straight(0)
    trajectory = constant_turn_rate_prediction(source, .2, 2, .1)
    packet = VehiclePacket(source, trajectory)
    assert not np.shares_memory(packet.state.position, source.position)
    assert not np.shares_memory(packet.trajectory[-1].position, trajectory[-1].position)
    source.position.flags.writeable = True
    source.position[:] = 100
    trajectory[-1].position.flags.writeable = True
    trajectory[-1].position[:] = 100
    np.testing.assert_array_equal(packet.state.position, [0,0,0])
    assert np.max(packet.trajectory[-1].position) < 1.
    with pytest.raises(ValueError):
        packet.state.position[0] = 5


@pytest.mark.parametrize('kwargs', [
    {'mode':'oracle'}, {'horizon':-1}, {'horizon':True}, {'dt':0}, {'dt':np.nan},
    {'delay_steps':.5}, {'delay_steps':-1}, {'publish_every_steps':0},
    {'drop_probability':1.01}, {'drop_probability':np.nan}, {'seed':-1},
    {'prediction_steps':-1},
])
def test_reject_invalid_channel_parameters(kwargs):
    arguments = dict(mode='state_cv', horizon=2, dt=.1)
    arguments.update(kwargs)
    with pytest.raises(ValueError):
        V2VChannel(**arguments)


def test_reject_bad_clock_frame_or_trajectory_without_advancing_channel():
    channel = V2VChannel('state_cv', 2, .1)
    with pytest.raises(ValueError, match='consecutive'):
        channel.predict(1, straight(1))
    with pytest.raises(ValueError, match='timestamp'):
        channel.predict(0, straight(1))
    channel.predict(0, straight(0))
    with pytest.raises(ValueError, match='consecutive'):
        channel.predict(0, straight(0))
    with pytest.raises(ValueError, match='shared world frame'):
        VehiclePacket(straight(0), frame_id='another_origin')
    with pytest.raises(ValueError, match='strictly increasing'):
        VehiclePacket(straight(0), (straight(0), straight(0)))
    with pytest.raises(ValueError, match='begin at the source'):
        VehiclePacket(straight(0), (straight(1),))
    with pytest.raises(ValueError, match='before its source'):
        sample_packet(VehiclePacket(straight(1)), [0., .1])
