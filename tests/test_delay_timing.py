"""Check actual execution timing with a scripted controller and real MuJoCo."""
import json
from pathlib import Path
import sys
import numpy as np
import pytest
from drone_following.controller import ControlSolution, SolveFailure

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from run_delay_study import simulate


class ScriptedController:
    def __init__(self, fail_at=None):
        self.calls = 0
        self.fail_at = fail_at

    def solve(self, state, prediction, **feedback):
        call = self.calls; self.calls += 1
        if call == self.fail_at:
            raise SolveFailure(dict(reason='scripted rejection', accepted=False, solve_ms=1.))
        action = np.array([.2*(call+1), 0, 0, .1])
        x = np.r_[state.position, state.velocity, state.yaw,
                  feedback['attitude_rpy'][:2], feedback['body_angular_velocity'], feedback['yaw_reference']]
        states = np.tile(x[:, None], (1, len(prediction)))
        controls = np.tile(action[:, None], (1, len(prediction)-1))
        return ControlSolution(action, states, dict(accepted=True, solve_ms=1., prediction_inputs=controls.tolist()))


def config():
    c = json.loads((ROOT/'configs/framing_inner_loop_smooth_torque.json').read_text())
    c.update(duration_s=.8, horizon=2)
    return c


@pytest.mark.parametrize('delay,starts,origins', [
    (0, list(range(8)), list(range(8))),
    (1, list(range(7)), [-1, 0, 1, 2, 3, 4, 5, 6]),
    (2, [0, 2, 4], [-1, -1, 0, 0, 1, 1, 2, 2]),
    (3, [0, 3], [-1, -1, -1, 0, 0, 0, 1, 1]),
])
def test_physics_advances_while_old_input_is_held(delay, starts, origins):
    c = config(); m, events, a, communication = simulate(c, 'delayed_state_cv', delay, ScriptedController())
    assert m['completed'] and m['executed_steps'] == 8
    assert [e['step'] for e in events] == starts
    np.testing.assert_array_equal(a['solve_steps'], starts)
    np.testing.assert_array_equal(a['apply_steps'], np.array(starts)+delay)
    np.testing.assert_array_equal(a['command_origin_decision'], origins)
    assert len(communication) == 8
    assert m['plant_parameters_and_final_diagnostics']['physics_steps'] == 400
    assert np.all(np.diff(a['drone'][:, 0]) > 0)  # Initial velocity persists during latency.
    for k, origin in enumerate(origins):
        if origin < 0:
            np.testing.assert_array_equal(a['inputs'][k], np.zeros(4))
            assert np.isnan(a['active_drone_state_age_s'][k])
        else:
            e = events[origin]
            np.testing.assert_array_equal(a['inputs'][k], e['action'])
            assert a['active_drone_state_age_s'][k] == pytest.approx((k-e['step'])*.1)
            assert a['active_car_message_age_s'][k] == pytest.approx(communication[e['step']]['age_s']+(k-e['step'])*.1)
            np.testing.assert_array_equal(e['feedback_state'], a['drone'][e['step']])


def test_failed_job_stops_only_when_result_arrives_and_never_applies():
    m, events, a, communication = simulate(config(), 'current_state_cv', 2, ScriptedController(fail_at=1))
    assert not m['completed'] and m['executed_steps'] == 4
    assert m['termination']['step'] == 4
    assert [e['step'] for e in events] == [0, 2]
    assert events[1]['ready_step'] == 4 and events[1]['applied_step'] is None
    np.testing.assert_array_equal(a['command_origin_decision'], [-1, -1, 0, 0])
    assert len(a['drone']) == 5 and len(communication) == 5
    assert m['plant_parameters_and_final_diagnostics']['physics_steps'] == 200


@pytest.mark.parametrize('delay', [-1, True, .5])
def test_invalid_delay_is_rejected(delay):
    with pytest.raises(ValueError): simulate(config(), 'current_state_cv', delay, ScriptedController())


@pytest.mark.parametrize('corruption', ['early_application', 'future_feedback', 'wrong_hold', 'wrong_age'])
def test_timing_audit_detects_execution_and_causality_corruption(corruption):
    sys.path.insert(0, str(ROOT/'tools'))
    from audit_delay_study import check_timing
    from audit_tracking_results import Check
    c=config(); _, events, a, communication=simulate(c,'delayed_state_cv',2,ScriptedController())
    valid=Check();check_timing(a,events,communication,c,2,'delayed_state_cv',valid)
    assert not valid.errors
    if corruption=='early_application': events[0]['applied_step']=1
    if corruption=='future_feedback': events[0]['feedback_state']=a['drone'][2].tolist()
    if corruption=='wrong_hold': a['inputs'][0]=events[0]['action']
    if corruption=='wrong_age': a['active_car_message_age_s'][3]=0
    check=Check();check_timing(a,events,communication,c,2,'delayed_state_cv',check)
    assert check.errors


def test_physics_rate_replay_preserves_control_sample_states():
    sys.path.insert(0,str(ROOT/'tools'))
    from audit_actual_margins import replay_margins
    from audit_tracking_results import Check
    c=config();_,_,a,_=simulate(c,'current_state_cv',2,ScriptedController())
    check=Check();report=replay_margins(a,c,check)
    assert not check.errors
    assert report['physics_steps']==400
    assert report['max_control_sample_state_difference']<1e-12
