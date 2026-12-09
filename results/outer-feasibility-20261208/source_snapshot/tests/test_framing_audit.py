"""Adversarial saved-evidence checks for hard/soft outer-region auditing."""
import copy
import json
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
import audit_framing_results as audit


def evidence(mode='soft', outside=True):
    cfg = json.loads((ROOT/'configs/framing_objectives.json').read_text())
    cfg['horizon'] = 2
    cfg['framing_mpc']['outer_constraint_mode'] = mode
    cfg['framing_mpc']['outer_slack_weight'] = 1000.
    height = .75+12*np.tan(np.deg2rad(25.))
    state = np.array([-26. if outside else -12., 0., height, 4., 0., 0., 0., 0., 0.])
    arrays = {'drone_predictions': np.tile(state[None, :, None], (1, 1, 3)),
              'car_predictions': np.zeros((1, 3, 7)),
              'euler_rpy_rad': np.zeros((1, 3))}
    solver = {'following_objective': 'region', 'image_area_weight': 0., 'visibility_target': 'box',
              'prediction_slack_max': {'distance_normalized': 0., 'fov_normalized': 0., 'depth_normalized': 0.},
              'prediction_region_slack_max_m': 11. if outside else 0.}
    if mode == 'soft':
        faces = np.zeros((6, 2)); faces[3] = 1. if outside else 0.
        solver.update(outer_constraint_mode='soft', outer_slack_weight=1000.,
                      prediction_outer_slack_faces_m=faces.tolist(),
                      prediction_outer_slack_max_m=float(faces.max()))
    return cfg, arrays, [{'solver': solver}]


def inspect(cfg, arrays, logs):
    check = audit.base.Check()
    summary = audit.check_predicted_constraints(
        'framing_region--mujoco_rigid_body--current_state_cv', arrays, logs, cfg, check)
    return check, summary


def test_soft_bound_accepts_covered_violation_and_reports_it():
    check, summary = inspect(*evidence())
    assert check.errors == []
    assert summary['maximum_predicted_outer_region_face_violation_m'] == pytest.approx(1.)
    assert summary['maximum_logged_outer_slack_m'] == pytest.approx(1.)
    assert summary['predicted_outer_region_outside_fraction'] == 1.
    assert summary['maximum_outer_face_violation_above_corresponding_slack_m'] == 0.


@pytest.mark.parametrize('corruption', ['wrong_face', 'wrong_stage'])
def test_horizon_maximum_cannot_cover_another_face_or_stage(corruption):
    cfg, arrays, logs = evidence()
    faces = np.array(logs[0]['solver']['prediction_outer_slack_faces_m'])
    if corruption == 'wrong_face':
        faces[0] = faces[3]; faces[3] = 0.
    else:
        faces[3, 0] = 0.
    logs[0]['solver']['prediction_outer_slack_faces_m'] = faces.tolist()
    # The horizon maximum remains 1 m, so a maximum-only audit would miss this.
    check, _ = inspect(cfg, arrays, logs)
    assert any('its own face/stage slack' in error for error in check.errors)


@pytest.mark.parametrize('corruption', ['negative', 'nan', 'shape', 'missing'])
def test_invalid_outer_slack_evidence_is_rejected(corruption):
    cfg, arrays, logs = evidence()
    solver = logs[0]['solver']
    faces = np.array(solver['prediction_outer_slack_faces_m'])
    if corruption == 'negative': faces[0, 0] = -.01
    if corruption == 'nan': faces[0, 0] = np.nan
    if corruption == 'shape': faces = faces.T
    solver['prediction_outer_slack_faces_m'] = faces.tolist()
    if corruption == 'missing': del solver['prediction_outer_slack_faces_m']
    check, _ = inspect(cfg, arrays, logs)
    assert check.errors


@pytest.mark.parametrize('key,value', [('prediction_outer_slack_max_m', 2.),
                                     ('outer_slack_weight', 123.),
                                     ('outer_constraint_mode', 'hard')])
def test_outer_metadata_must_match_config_and_faces(key, value):
    cfg, arrays, logs = evidence()
    logs[0]['solver'][key] = value
    check, _ = inspect(cfg, arrays, logs)
    assert check.errors


def test_legacy_hard_logs_remain_supported_and_outer_violation_rejected():
    check, summary = inspect(*evidence(mode='hard', outside=False))
    assert check.errors == []
    assert summary['outer_constraint_mode'] == 'hard'
    assert summary['maximum_logged_outer_slack_m'] is None
    check, _ = inspect(*evidence(mode='hard', outside=True))
    assert any('predicted hard outer region' in error for error in check.errors)


def test_actual_outer_distance_is_not_hidden_or_confused_with_face_slack():
    cfg, _, _ = evidence()
    height = .75+12*np.tan(np.deg2rad(25.))
    arrays = {'drone': np.array([[-26., 13., height, 0., 0., 0., 0.]]),
              'car': np.zeros((1, 7)), 'quaternion_wxyz': np.array([[1., 0., 0., 0.]])}
    metrics, _, _ = audit.independent_framing(arrays, cfg)
    assert metrics['framing_outer_region_outside_fraction'] == 1.
    # Two 1 m face violations give a sqrt(2) m distance to the original box.
    assert metrics['framing_outer_region_max_violation_m'] == pytest.approx(np.sqrt(2))


def test_soft_outer_does_not_relax_hard_center_depth():
    cfg, arrays, logs = evidence(outside=False)
    changed = copy.deepcopy(arrays)
    changed['drone_predictions'][0, 6, 1:] = np.pi
    check, _ = inspect(cfg, changed, logs)
    assert any('predicted hard center depth' in error for error in check.errors)
