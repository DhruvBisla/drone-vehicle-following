import casadi as ca
import numpy as np
import pytest

from drone_following.geometry import (camera_rotation, ellipsoid_area, optical_coordinates,
    project, reference_area, relative_velocity, face_excursions)
from drone_following.metrics import sample_metrics, summarize
from drone_following.mujoco_plant import MuJoCoPlant
from drone_following.parameters import CAR_SIZE, load_config
from drone_following.state import DroneState, CarState


def test_physical_area_and_projection_match_independent_matrix_calculation():
    rng = np.random.default_rng(42)
    camera = load_config()['camera']
    for _ in range(20):
        point = rng.uniform([-3, -2, 2], [3, 2, 25])
        q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
        x, y, z = point
        jacobian = np.array([[1/z, 0, -x/z**2], [0, 1/z, -y/z**2]])
        shape = q @ np.diag((CAR_SIZE/2)**2) @ q.T
        expected = np.pi*np.sqrt(np.linalg.det(jacobian @ shape @ jacobian.T))
        assert float(ellipsoid_area(ca.DM(point), ca.DM(q))) == pytest.approx(expected, rel=2e-14)
        np.testing.assert_allclose(np.asarray(project(ca.DM(point), camera)).ravel(),
            point[:2]/z/np.tan(np.deg2rad([70, 45])/2), rtol=1e-15)
    assert reference_area(camera) == pytest.approx(.017493216599137724, rel=1e-12)


def test_camera_transform_matches_mujoco_after_coupled_motion():
    cfg = load_config()
    plant = MuJoCoPlant(DroneState([-12, 0, 7], [4, 0, 0], .3), .1)
    for _ in range(6):
        plant.step([2, -1, .4], .6)
    point = np.array([3., 2., .75])
    xyz = np.asarray(optical_coordinates(ca.DM(plant.full_state()), ca.DM(point), cfg['camera'])).ravel()
    uv, depth = plant.camera_coordinates(point)
    np.testing.assert_allclose(xyz[:2]/xyz[2], uv, atol=2e-14)
    assert xyz[2] == pytest.approx(depth, abs=2e-14)


def test_relative_velocity_and_uniform_region_faces():
    center, velocity, rate = np.array([3., 4., .75]), np.array([4., 1., 0.]), .2
    for offset in ([-12., 0., 7.], [-7., 3., 9.]):
        offset = np.array(offset)
        drone_velocity = velocity+np.cross([0, 0, rate], offset)
        residual = relative_velocity(ca.DM(center+offset), ca.DM(drone_velocity), ca.DM(center), ca.DM(velocity), rate)
        np.testing.assert_allclose(np.asarray(residual), 0., atol=1e-15)
        zero_rate = relative_velocity(ca.DM(center+offset), ca.DM(drone_velocity), ca.DM(center), ca.DM(velocity), 0.)
        np.testing.assert_allclose(np.asarray(zero_rate).ravel(), drone_velocity-velocity)
    lo, hi = [-15, -4, 5], [-6, 4, 10]
    np.testing.assert_array_equal(face_excursions([-12, 0, 7], lo, hi), np.zeros(6))
    np.testing.assert_array_equal(face_excursions([-16, 6, 12], lo, hi), [0, 2, 2, 1, 0, 0])


def test_invalid_projection_is_reported_not_dropped():
    cfg = load_config()
    state = np.zeros(13); state[:3] = [12, 0, 6]
    sample = sample_metrics(state, CarState(0., [0, 0, 0], [4, 0, 0], 0.), cfg)
    assert not sample['projection_valid'] and not sample['whole_car_visible']
    arrays = {key: np.array([value]) for key, value in sample.items()}
    arrays['inputs'] = np.empty((0, 4))
    result = summarize(arrays, cfg)
    assert result['invalid_projection_samples'] == 1
    assert result['center_image_rms'] is None and result['area_relative_error_rms'] is None
