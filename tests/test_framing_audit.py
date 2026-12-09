"""Adversarial saved-evidence checks for outer bounds and braking reserves."""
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


GUARD = {'deceleration_mps2': 3., 'altitude_buffer_m': .5}


def guarded_evidence():
    cfg, arrays, logs = evidence(outside=False)
    cfg['framing_mpc']['vertical_braking_guard'] = GUARD.copy()
    solver = logs[0]['solver']
    solver['vertical_braking_guard'] = GUARD.copy()
    refresh_predicted_margin(arrays, logs)
    return cfg, arrays, logs


def refresh_predicted_margin(arrays, logs):
    prediction = arrays['drone_predictions'][0]
    # Fixture uses the direct algebra, independently of the audit's hypot form.
    vz = prediction[5, 1:]
    down = .5*(np.sqrt(vz*vz+.0001)-vz)
    minimum = np.min(prediction[2, 1:]-2.5-down*down/6.)
    logs[0]['solver']['prediction_min_vertical_braking_margin_m'] = float(minimum)


def test_braking_reserve_uses_descent_and_world_altitude():
    margins = audit.independent_braking_margin(np.full(3, 4.), np.array([-3., 0., 3.]), GUARD)
    assert margins[0] == pytest.approx(-8.333321759e-6, abs=1e-12)
    assert margins[1] == pytest.approx(1.5-.000025/6.)
    assert margins[2] == pytest.approx(1.5, abs=2e-11)
    assert np.all(np.diff(margins) > 0.)
    # At world z = 4.5 m there is positive margin during a 3 m/s descent.
    # Subtracting the 0.75 m car-center offset would incorrectly reject it.
    assert audit.independent_braking_margin(4.5, -3., GUARD) > 0.
    assert audit.independent_braking_margin(4.5-.75, -3., GUARD) < 0.


def test_legacy_guard_is_optional_and_explicitly_disabled_logs_are_supported():
    cfg, arrays, logs = evidence(mode='hard', outside=False)
    check, summary = inspect(cfg, arrays, logs)
    assert check.errors == []
    assert summary['vertical_braking_guard'] is None
    assert summary['minimum_predicted_vertical_braking_margin_m'] is None
    logs[0]['solver'].update(vertical_braking_guard=None,
                             prediction_min_vertical_braking_margin_m=None)
    check, _ = inspect(cfg, arrays, logs)
    assert check.errors == []


def test_enabled_guard_checks_future_stages_but_only_diagnoses_initial_state():
    cfg, arrays, logs = guarded_evidence()
    arrays['drone_predictions'][0, 2, 0] = 2.4
    arrays['drone_predictions'][0, 5, 0] = -4.
    check, summary = inspect(cfg, arrays, logs)
    assert check.errors == []
    assert summary['minimum_initial_prediction_vertical_braking_margin_m'] < -2.7
    assert summary['minimum_predicted_vertical_braking_margin_m'] > 3.
    assert summary['maximum_vertical_braking_minimum_log_discrepancy_m'] < 1e-12


@pytest.mark.parametrize('stage', [1, 2])
def test_each_predicted_stage_must_satisfy_braking_reserve(stage):
    cfg, arrays, logs = guarded_evidence()
    arrays['drone_predictions'][0, 2, stage] = 4.
    arrays['drone_predictions'][0, 5, stage] = -3.2
    logs[0]['solver']['prediction_region_slack_max_m'] = 2.
    refresh_predicted_margin(arrays, logs)
    check, summary = inspect(cfg, arrays, logs)
    assert any('predicted vertical braking reserve' in error for error in check.errors)
    assert summary['minimum_predicted_vertical_braking_margin_m'] < -.2
    assert np.all(arrays['drone_predictions'][0, 2] > 2.)


@pytest.mark.parametrize('corruption', ['wrong_value', 'missing', 'nan', 'text', 'wrong_parameters', 'disabled'])
def test_braking_prediction_metadata_must_be_present_and_correct(corruption):
    cfg, arrays, logs = guarded_evidence()
    solver = logs[0]['solver']
    key = 'prediction_min_vertical_braking_margin_m'
    if corruption == 'wrong_value': solver[key] += .75
    if corruption == 'missing': del solver[key]
    if corruption == 'nan': solver[key] = float('nan')
    if corruption == 'text': solver[key] = 'unknown'
    if corruption == 'wrong_parameters': solver['vertical_braking_guard']['altitude_buffer_m'] = .25
    if corruption == 'disabled': solver['vertical_braking_guard'] = None
    check, _ = inspect(cfg, arrays, logs)
    assert any('vertical braking' in error for error in check.errors)


@pytest.mark.parametrize('guard', [False, {}, {'deceleration_mps2': 3.},
                                 {**GUARD, 'extra': 1},
                                 {**GUARD, 'deceleration_mps2': 0.},
                                 {**GUARD, 'deceleration_mps2': -3.},
                                 {**GUARD, 'deceleration_mps2': 6.1},
                                 {**GUARD, 'deceleration_mps2': float('inf')},
                                 {**GUARD, 'altitude_buffer_m': -.01},
                                 {**GUARD, 'altitude_buffer_m': float('nan')},
                                 {**GUARD, 'altitude_buffer_m': None}])
def test_invalid_braking_guard_configuration_is_rejected(guard):
    with pytest.raises(ValueError):
        audit.independent_braking_guard(guard)


def actual_guard_evidence():
    cfg, _, _ = guarded_evidence()
    arrays = {'drone': np.array([[-12., 0., 2.4, 0., 0., 0., 0.],
                                 [-12., 0., 6., 0., 0., -3., 0.]]),
              'car': np.zeros((2, 7)),
              'quaternion_wxyz': np.tile([1., 0., 0., 0.], (2, 1))}
    metrics, reference, derived = audit.independent_framing(arrays, cfg)
    arrays.update(derived)
    return cfg, arrays, {**metrics, 'framing_reference_area': reference}


def test_actual_negative_reserve_is_checked_and_reported_not_hidden():
    cfg, arrays, result = actual_guard_evidence()
    check = audit.base.Check()
    summary = audit.compare_framing('actual-negative-reserve', result, arrays, cfg, check)
    assert check.errors == []
    metrics = summary['independently_recomputed_metrics']
    assert metrics['framing_vertical_braking_min_margin_m'] == pytest.approx(-.1-.000025/6.)
    assert metrics['framing_vertical_braking_violation_fraction'] == .5
    # This negative observation is at the initial actual sample, which must
    # remain included even though predicted stage zero is diagnostic only.
    assert arrays['framing_vertical_braking_margin_m'][0] < 0.


@pytest.mark.parametrize('corruption', ['array', 'minimum', 'fraction'])
def test_actual_braking_array_and_metrics_cannot_disagree(corruption):
    cfg, arrays, result = actual_guard_evidence()
    if corruption == 'array': arrays['framing_vertical_braking_margin_m'] += .75
    if corruption == 'minimum': result['framing_vertical_braking_min_margin_m'] = 0.
    if corruption == 'fraction': result['framing_vertical_braking_violation_fraction'] = 0.
    check = audit.base.Check()
    audit.compare_framing('actual-corruption', result, arrays, cfg, check)
    assert any('framing_vertical_braking' in error for error in check.errors)


def soft_braking_evidence():
    cfg, arrays, logs = guarded_evidence()
    cfg['framing_mpc'].update(braking_constraint_mode='soft', braking_slack_weight=1000.)
    arrays['drone_predictions'][0, 2, 1] = 4.
    arrays['drone_predictions'][0, 5, 1] = -3.2
    solver = logs[0]['solver']
    solver.update(braking_constraint_mode='soft', braking_slack_weight=1000.,
                  prediction_vertical_braking_slack_m=[.3, 0.],
                  prediction_vertical_braking_slack_max_m=.3,
                  prediction_region_slack_max_m=2.)
    refresh_predicted_margin(arrays, logs)
    return cfg, arrays, logs


def test_soft_braking_accepts_covered_deficit_and_preserves_raw_margin():
    cfg, arrays, logs = soft_braking_evidence()
    check, summary = inspect(cfg, arrays, logs)
    assert check.errors == []
    assert summary['braking_constraint_mode'] == 'soft'
    assert summary['minimum_predicted_vertical_braking_margin_m'] < -.2
    assert summary['predicted_negative_vertical_braking_margin_fraction'] == .5
    assert summary['minimum_predicted_vertical_braking_margin_with_slack_m'] > .09
    assert summary['maximum_logged_vertical_braking_slack_m'] == .3
    assert summary['minimum_logged_vertical_braking_slack_m'] == 0.
    assert summary['maximum_vertical_braking_minimum_log_discrepancy_m'] < 1e-12


def test_braking_slack_at_a_different_stage_cannot_cover_deficit():
    cfg, arrays, logs = soft_braking_evidence()
    logs[0]['solver']['prediction_vertical_braking_slack_m'] = [0., .3]
    # The same horizon maximum is retained deliberately.
    check, summary = inspect(cfg, arrays, logs)
    assert any('deficit exceeds its own stage slack' in error for error in check.errors)
    assert summary['maximum_logged_vertical_braking_slack_m'] == .3
    assert summary['minimum_predicted_vertical_braking_margin_with_slack_m'] < -.2


@pytest.mark.parametrize('slack', [None, [.3], [[.3, 0.]], [[.3], [0.]],
                                  [.3, -.01], [.3, float('nan')],
                                  [.3, float('inf')]])
def test_invalid_soft_braking_slack_is_rejected(slack):
    cfg, arrays, logs = soft_braking_evidence()
    logs[0]['solver']['prediction_vertical_braking_slack_m'] = slack
    check, _ = inspect(cfg, arrays, logs)
    assert any('vertical braking slack' in error for error in check.errors)


@pytest.mark.parametrize('key,value', [
    ('prediction_vertical_braking_slack_max_m', .6),
    ('prediction_vertical_braking_slack_max_m', None),
    ('prediction_vertical_braking_slack_max_m', float('nan')),
    ('prediction_min_vertical_braking_margin_m', 0.),
    ('braking_constraint_mode', 'hard'),
    ('braking_constraint_mode', None),
    ('braking_slack_weight', 1.),
    ('braking_slack_weight', None),
    ('braking_slack_weight', 'unknown'),
])
def test_soft_braking_metadata_must_match_full_evidence(key, value):
    cfg, arrays, logs = soft_braking_evidence()
    logs[0]['solver'][key] = value
    check, _ = inspect(cfg, arrays, logs)
    assert any('vertical braking' in error for error in check.errors)


@pytest.mark.parametrize('key,value', [('prediction_vertical_braking_slack_m', [0., 0.]),
                                     ('prediction_vertical_braking_slack_max_m', 0.),
                                     ('braking_slack_weight', 1000.)])
def test_hard_braking_does_not_accept_unexpected_slack_fields(key, value):
    cfg, arrays, logs = guarded_evidence()
    logs[0]['solver'][key] = value
    check, _ = inspect(cfg, arrays, logs)
    assert any('non-soft braking mode' in error for error in check.errors)


@pytest.mark.parametrize('field,value', [('braking_constraint_mode', 'unknown'),
                                       ('braking_slack_weight', 0.),
                                       ('braking_slack_weight', float('nan')),
                                       ('vertical_braking_guard', None)])
def test_invalid_soft_braking_configuration_is_rejected(field, value):
    cfg, arrays, logs = soft_braking_evidence()
    cfg['framing_mpc'][field] = value
    check, _ = inspect(cfg, arrays, logs)
    assert check.errors


def test_soft_braking_does_not_relax_center_depth_constraint():
    cfg, arrays, logs = soft_braking_evidence()
    arrays['drone_predictions'][0, 6, 1:] = np.pi
    check, _ = inspect(cfg, arrays, logs)
    assert any('predicted hard center depth' in error for error in check.errors)


def test_soft_braking_actual_negative_margin_remains_an_observation():
    cfg, arrays, result = actual_guard_evidence()
    cfg['framing_mpc']['braking_constraint_mode'] = 'soft'
    check = audit.base.Check()
    summary = audit.compare_framing('actual-soft-negative', result, arrays, cfg, check)
    assert check.errors == []
    assert summary['independently_recomputed_metrics']['framing_vertical_braking_min_margin_m'] < 0.
    assert summary['independently_recomputed_metrics']['framing_vertical_braking_violation_fraction'] == .5


def inner_loop_evidence():
    cfg, original, old_logs = evidence(outside=False)
    cfg['tracking_mpc']['prediction_model'] = 'inner_loop'
    cfg['initial_state'][6] = .05
    steps, horizon = 2, cfg['horizon']
    omega = np.array([[0., 0., 0.], [.1, .2, .3], [.4, .5, .6]])
    controls = np.zeros((steps, 4, horizon))
    controls[:, 3] = [[.2, -.4], [.3, -.5]]
    yawref = np.array([.05, .07, .10])
    prediction = np.zeros((steps, 13, horizon+1))
    prediction[:, :9] = original['drone_predictions'][0]
    prediction[:, 9:12, 0] = omega[:-1]
    prediction[:, 12, 0] = yawref[:-1]
    prediction[:, 12, 1:] = yawref[:-1, None]+cfg['dt']*np.cumsum(controls[:, 3], axis=1)
    arrays = {**original, 'drone_predictions': prediction, 'control_predictions': controls,
              'car_predictions': np.tile(original['car_predictions'], (steps, 1, 1)),
              'euler_rpy_rad': np.zeros((steps+1, 3)),
              'inputs': controls[:, :, 0].copy(),
              'angular_velocity_body_rad_s': omega, 'yaw_reference_rad': yawref}
    logs = []
    for k in range(steps):
        row = copy.deepcopy(old_logs[0])
        row['solver'].update(prediction_model='inner_loop', prediction_state_dim=13,
                             prediction_inputs=controls[k].tolist())
        row['plant'] = {'angular_velocity_body_rad_s': omega[k+1].tolist(),
                        'yaw_reference_rad': float(yawref[k+1])}
        logs.append(row)
    return cfg, arrays, logs


def inspect_inner_loop(cfg, arrays, logs):
    check = audit.base.Check()
    result = audit.check_inner_loop_evidence('inner-loop-fixture', arrays, logs, cfg, check)
    return check, result


def test_inner_loop_feedback_and_full_horizon_integral_are_consistent():
    cfg, arrays, logs = inner_loop_evidence()
    check, summary = inspect_inner_loop(cfg, arrays, logs)
    assert check.errors == []
    assert summary['checked']
    assert summary['maximum_initial_body_omega_discrepancy_rad_s'] == 0.
    assert summary['maximum_actual_yaw_reference_integral_discrepancy_rad'] < 1e-12
    assert summary['maximum_predicted_yaw_reference_integration_residual_rad'] < 1e-12
    check, _ = inspect(cfg, arrays, logs)
    assert check.errors == []


@pytest.mark.parametrize('component', ['omega', 'yawref'])
def test_inner_loop_initial_feedback_cannot_use_post_action_future_sample(component):
    cfg, arrays, logs = inner_loop_evidence()
    if component == 'omega':
        arrays['drone_predictions'][:, 9:12, 0] = arrays['angular_velocity_body_rad_s'][1:]
    else:
        arrays['drone_predictions'][:, 12, 0] = arrays['yaw_reference_rad'][1:]
    check, _ = inspect_inner_loop(cfg, arrays, logs)
    assert any('initial' in error and 'current feedback' in error for error in check.errors)


def test_inner_loop_yaw_memory_cannot_be_reset_to_actual_yaw():
    cfg, arrays, logs = inner_loop_evidence()
    arrays['drone_predictions'][:, 12, 0] = arrays['drone_predictions'][:, 6, 0]
    check, _ = inspect_inner_loop(cfg, arrays, logs)
    assert any('initial yaw reference' in error for error in check.errors)


@pytest.mark.parametrize('corruption', ['stage_shift', 'first_applied', 'yaw_integral', 'logged_input'])
def test_inner_loop_full_future_inputs_have_correct_stage_alignment(corruption):
    cfg, arrays, logs = inner_loop_evidence()
    if corruption == 'stage_shift':
        arrays['control_predictions'] = arrays['control_predictions'][:, :, ::-1].copy()
        for k, row in enumerate(logs): row['solver']['prediction_inputs'] = arrays['control_predictions'][k].tolist()
    if corruption == 'first_applied': arrays['inputs'][0, 0] = .1
    if corruption == 'yaw_integral': arrays['drone_predictions'][0, 12, 2] += .01
    if corruption == 'logged_input': logs[0]['solver']['prediction_inputs'][0][1] = .1
    check, _ = inspect_inner_loop(cfg, arrays, logs)
    assert check.errors
    if corruption == 'stage_shift':
        assert any('predicted yaw reference stage integration' in error for error in check.errors)


@pytest.mark.parametrize('channel,value,expected', [(0, 6.01, 'acceleration'),
                                                   (3, 2.01, 'yaw-rate'),
                                                   (2, -6., 'force-cone'),
                                                   (2, 20., 'thrust-norm')])
def test_inner_loop_future_input_constraints_check_later_horizon_stage(channel, value, expected):
    cfg, arrays, logs = inner_loop_evidence()
    controls = arrays['control_predictions']
    if expected == 'force-cone': controls[0, 0, 1] = 6.
    controls[0, channel, 1] = value
    logs[0]['solver']['prediction_inputs'] = controls[0].tolist()
    check, _ = inspect_inner_loop(cfg, arrays, logs)
    assert any(expected in error for error in check.errors)


@pytest.mark.parametrize('key', ['angular_velocity_body_rad_s', 'yaw_reference_rad', 'control_predictions'])
def test_inner_loop_saved_feedback_and_input_arrays_are_required(key):
    cfg, arrays, logs = inner_loop_evidence()
    del arrays[key]
    check, summary = inspect_inner_loop(cfg, arrays, logs)
    assert check.errors
    assert not summary['checked']


@pytest.mark.parametrize('key', ['angular_velocity_body_rad_s', 'yaw_reference_rad'])
def test_inner_loop_post_action_logs_must_match_next_actual_sample(key):
    cfg, arrays, logs = inner_loop_evidence()
    logs[0]['plant'][key] = arrays[key][0].tolist()
    check, _ = inspect_inner_loop(cfg, arrays, logs)
    assert any('post-action' in error for error in check.errors)


@pytest.mark.parametrize('field,value', [('prediction_model', 'attitude_lag'), ('prediction_state_dim', 9)])
def test_inner_loop_model_metadata_must_match_config(field, value):
    cfg, arrays, logs = inner_loop_evidence()
    logs[0]['solver'][field] = value
    check, _ = inspect(cfg, arrays, logs)
    assert any('prediction' in error and 'disagrees' in error for error in check.errors)


def dynamics_consistent_evidence():
    from drone_following.inner_loop_model import make_inner_loop_step

    cfg, arrays, logs = inner_loop_evidence()
    cfg['tracking_mpc']['inner_loop_substeps'] = 5
    predictor = make_inner_loop_step(dt=cfg['dt'], substeps=5)
    for k in range(len(arrays['inputs'])):
        for j in range(cfg['horizon']):
            arrays['drone_predictions'][k, :, j+1] = np.asarray(
                predictor(arrays['drone_predictions'][k, :, j], arrays['control_predictions'][k, :, j])).ravel()
    return cfg, arrays, logs


def test_same_model_recurrence_checks_every_saved_transition():
    cfg, arrays, logs = dynamics_consistent_evidence()
    check = audit.base.Check()
    report = audit.check_same_model_dynamics('consistent', arrays, cfg, check)
    assert check.errors == []
    assert report['transition_count'] == len(arrays['inputs'])*cfg['horizon'] == 4
    assert report['maximum_absolute_residual'] < 1e-12
    assert report['prediction_substeps'] == 5
    assert 'does not independently validate predictor equations' in report['scope']


def test_same_model_audit_requires_the_archived_smoothing_coefficient():
    from drone_following.inner_loop_model import make_inner_loop_step

    cfg, arrays, _ = inner_loop_evidence()
    cfg['tracking_mpc']['inner_loop_torque_smoothing_Nm'] = .001
    cfg['constraint_tolerance'] = 1e-10
    predictor = make_inner_loop_step(dt=cfg['dt'], torque_smoothing_Nm=.001)
    arrays['drone_predictions'][:, 9:12, 0] = [2., -2., 2.]
    for k in range(len(arrays['inputs'])):
        for j in range(cfg['horizon']):
            arrays['drone_predictions'][k, :, j+1] = np.asarray(
                predictor(arrays['drone_predictions'][k, :, j], arrays['control_predictions'][k, :, j])).ravel()
    check = audit.base.Check()
    report = audit.check_same_model_dynamics('smoothed', arrays, cfg, check)
    assert not check.errors
    assert report['predictor_torque_smoothing_Nm'] == .001
    cfg['tracking_mpc'].pop('inner_loop_torque_smoothing_Nm')
    check = audit.base.Check()
    audit.check_same_model_dynamics('wrong-predictor', arrays, cfg, check)
    assert any('same-model future dynamics residual' in error for error in check.errors)


@pytest.mark.parametrize('executed_step,future_stage,component', [(0, 1, 0), (1, 2, 5), (1, 1, 9)])
def test_single_future_state_corruption_is_detected_without_changing_feedback_or_inputs(executed_step, future_stage, component):
    cfg, arrays, logs = dynamics_consistent_evidence()
    initial_states = arrays['drone_predictions'][:, :, 0].copy()
    yaw_memory = arrays['drone_predictions'][:, 12].copy()
    controls = arrays['control_predictions'].copy()
    arrays['drone_predictions'][executed_step, component, future_stage] += .02
    assert np.array_equal(arrays['drone_predictions'][:, :, 0], initial_states)
    assert np.array_equal(arrays['drone_predictions'][:, 12], yaw_memory)
    assert np.array_equal(arrays['control_predictions'], controls)
    feedback_check, _ = inspect_inner_loop(cfg, arrays, logs)
    assert feedback_check.errors == []  # Existing feedback/force/integral checks alone cannot see it.
    check = audit.base.Check()
    report = audit.check_same_model_dynamics('corrupted', arrays, cfg, check)
    assert report['transition_count'] == 4
    assert report['maximum_absolute_residual'] >= .019999
    assert any('same-model future dynamics residual' in error for error in check.errors)


@pytest.mark.parametrize('partial,names,accepted', [(False, ['a'], False),
                                                  (True, ['a'], True),
                                                  (True, ['a', 'a'], False),
                                                  (True, ['unknown'], False),
                                                  (True, [], False),
                                                  (False, ['a', 'b'], True)])
def test_partial_matrix_is_opt_in_and_does_not_hide_duplicate_or_unknown_cases(partial, names, accepted):
    check = audit.base.Check()
    report = audit.check_run_matrix(names, {'a', 'b'}, check, partial)
    assert (not check.errors) == accepted
    assert report['unrecorded_runs'] == sorted({'a', 'b'}-set(names))
    assert report['matrix_complete'] == (set(names) == {'a', 'b'} and len(names) == 2)
