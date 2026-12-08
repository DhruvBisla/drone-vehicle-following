import numpy as np
import pytest
from drone_following.state import CarState, DroneState
from drone_following.v2v import transmit_current_state, predict_constant_velocity, StatePacket
from drone_following.camera import Camera
from drone_following.dynamics import step
from drone_following.controller import validate_solution, MPCController, SolveFailure


def test_v2v_snapshot_does_not_alias_caller_or_change_past_predictions():
    p = np.array([1., 2., 0.])
    state = CarState(3., p, [4, 0, 0], .5)
    packet = transmit_current_state(state)
    p[:] = 100
    pred = predict_constant_velocity(packet, 2, .1)
    np.testing.assert_allclose(pred[-1].position, [1.8, 2, 0])
    assert pred[-1].timestamp == 3.2
    assert pred[-1].yaw == .5
    assert not np.shares_memory(state.position, packet.state.position)
    with pytest.raises(ValueError):
        packet.state.position[0] = 5


def test_unknown_frame_is_rejected():
    packet = StatePacket(CarState(0, [0,0,0], [0,0,0], 0), 0, 'other_origin')
    with pytest.raises(ValueError, match='shared world frame'):
        predict_constant_velocity(packet, 10, .1)


def test_double_integrator_is_invariant_to_subdivision_for_constant_input():
    s = DroneState([1,2,3], [4,-2,.5], .2)
    full = step(s, [.4, .1, -.2], .3, .6)
    half = step(step(s, [.4,.1,-.2], .3, .3), [.4,.1,-.2], .3, .3)
    np.testing.assert_allclose(full.position, half.position)
    np.testing.assert_allclose(full.velocity, half.velocity)
    assert full.yaw == pytest.approx(half.yaw)


def test_camera_center_behind_and_right_for_rotated_drone():
    camera = Camera()
    drone = DroneState([2,3,10], [0,0,0], np.pi/2)
    origin, rot = camera.pose(drone)
    np.testing.assert_allclose(rot.T @ rot, np.eye(3), atol=1e-12)
    assert np.linalg.det(rot) == pytest.approx(1)
    pixel, depth, visible = camera.project(origin + 10*rot[:,2], drone)
    np.testing.assert_allclose(pixel, [320,240]); assert visible
    right, _, _ = camera.project(origin + 10*rot[:,2] + rot[:,0], drone)
    assert right[0] > pixel[0]
    pixel, depth, visible = camera.project(origin - rot[:,2], drone)
    assert pixel is None and depth < 0 and not visible


@pytest.mark.parametrize("success,g,upper", [(False,[0],[1]),(True,[float('nan')],[1]),(True,[2],[1])])
def test_reject_failed_nonfinite_or_constraint_violating_solution(success,g,upper):
    with pytest.raises(ValueError):
        validate_solution(np.zeros((7,2)),np.zeros((4,1)),[np.zeros(1)],np.array(g),np.array([-1]),np.array(upper),success,1e-4)


def test_camera_is_invariant_to_common_world_translation():
    camera = Camera()
    drone = DroneState([-10,0,10], [0,0,0], .3)
    origin, rotation = camera.pose(drone)
    point = origin + 10*rotation[:,2] + rotation[:,0]
    shift = np.array([10000.,2000.,0.])
    shifted = DroneState(drone.position + shift, drone.velocity, drone.yaw)
    np.testing.assert_allclose(camera.project(point+shift, shifted)[0], camera.project(point, drone)[0])


def test_cone_mode_rejected_before_mixing_slack_units():
    with pytest.raises(ValueError, match='pyramid'):
        MPCController(fov_mode='cone')


def test_infeasible_altitude_stops_without_returning_debug_action():
    controller = MPCController(horizon=2)
    car = CarState(0, [10,0,0], [0,0,0], 0)
    prediction = predict_constant_velocity(transmit_current_state(car), 2, .1)
    with pytest.raises(SolveFailure) as caught:
        controller.solve(DroneState([0,0,-100], [0,0,0], 0), prediction)
    assert caught.value.diagnostics['accepted'] is False
    assert controller.previous is None
