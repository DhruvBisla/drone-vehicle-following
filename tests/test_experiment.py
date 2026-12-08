import json
from pathlib import Path
import runpy

import numpy as np
import pytest
from drone_following.scenarios import car_trajectory

ROOT = Path(__file__).resolve().parents[1]
RUNNER = runpy.run_path(str(ROOT/'scripts/run_tracking_experiment.py'))


def test_configuration_rejects_silent_plant_or_camera_changes():
    cfg = json.loads((ROOT/'configs/tracking_experiment.json').read_text())
    RUNNER['validate_config'](cfg)
    cfg['plants'] = ['mujoco_rigid_bdy']
    with pytest.raises(ValueError, match='plants'): RUNNER['validate_config'](cfg)
    cfg['plants'] = ['mujoco_rigid_body']
    cfg['tracking_mpc']['cam_tilt_deg'] = 45
    with pytest.raises(ValueError, match='geometry'): RUNNER['validate_config'](cfg)


def test_full_duration_communication_comparison_has_common_coverage(tmp_path):
    cfg = json.loads((ROOT/'configs/tracking_experiment.json').read_text())
    cfg['duration_s'] = 1.0
    car = car_trajectory(10+cfg['horizon']+1, cfg['dt'])
    report = RUNNER['evaluate_communication'](cfg, car, tmp_path)
    assert all(row['evaluated_source_steps'] == 10 for row in report)
    assert report[-1]['position_rmse_m_all_horizons'] == 0
    a, b = report[1]['final_channel_diagnostics'], report[2]['final_channel_diagnostics']
    assert a['received_count'] == b['received_count']
    assert a['dropped_count'] == b['dropped_count']


def test_held_out_route_velocity_and_yaw_match_positions():
    dt = .001
    route = car_trajectory(1001, dt, 'smooth_lane_change')
    np.testing.assert_allclose(np.gradient(route[:, :3], dt, axis=0)[1:-1], route[1:-1, 3:6], atol=1e-6)
    np.testing.assert_allclose(np.arctan2(route[:, 4], route[:, 3]), route[:, 6])
