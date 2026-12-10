import json

import numpy as np

from drone_following.controller import MPCController, SolveFailure
from drone_following.parameters import load_config
from drone_following.simulation import run, simulate


def test_short_run_records_actual_feedback_inputs_and_predictions():
    cfg = load_config(); cfg.update(horizon=3, duration_s=.2)
    arrays, summary, decisions = simulate(cfg)
    assert summary['completed'] and len(decisions) == 2
    np.testing.assert_allclose(arrays['drone_predictions'][:, 0, :], arrays['drone'][:-1], atol=1e-7)
    np.testing.assert_array_equal(arrays['control_predictions'][:, 0, :], arrays['inputs'])
    np.testing.assert_allclose(np.diff(arrays['drone'][:, 12]), cfg['dt']*arrays['inputs'][:, 3], atol=1e-12)
    assert arrays['preferred_slack'].shape == (2, 3, 6)
    assert arrays['outer_slack'].shape == (2, 3, 6)
    assert all(d['accepted'] for d in decisions)
    assert arrays['projection_valid'].all()


def test_failed_solve_saves_partial_run_without_applying_input(tmp_path, monkeypatch):
    cfg = load_config(); cfg.update(horizon=3, duration_s=.2)
    def fail(self):
        raise SolveFailure(dict(accepted=False, reason='injected failure', return_status='Maximum_Iterations_Exceeded', solve_ms=1.))
    monkeypatch.setattr(MPCController, '_solve_once', fail)
    path = tmp_path/'run'
    summary = run(cfg, path)
    assert not summary['completed'] and summary['executed_steps'] == 0
    assert summary['plant']['physics_steps'] == 0
    with np.load(path/'trajectory.npz') as data:
        assert data['drone'].shape == (1, 13)
        assert data['inputs'].shape == (0, 4)
        assert data['failed_forecast'].shape == (4, 7)
    assert len(json.loads((path/'decisions.json').read_text())[0]['attempts']) == 2
