# Full cold-restart matrix

This study expands the previous four-condition pilot to all 18 conditions: two routes, three framing objectives and three information modes. The comparison is against the frozen adaptive inner-loop matrix with recovery disabled, not against a mixture of controller models.

The model, costs, constraints, horizon, physical plant and communication realization are held fixed. A normal solve failure permits exactly one cold restart; it preserves the last executed action and current internal-state feedback. Both attempts must pass the same success/residual gate. External/administrative interruptions are excluded from retry. The default remains recovery disabled.

The main matrix runs from `configs/framing_inner_loop_cold_restart.json`, with the numerical implementation frozen in `source_snapshot`. Run `scripts/summarize_cold_restart.py <candidate-root>` only when all 18 cases have been recorded. The summary separately counts primary failures, accepted/rejected retries, and executed commands, and stores common-prefix quality alongside full-record metrics. It rejects incomplete matrices, changed costs/constraints, changed physical/predictor sources, mismatched communication arrays, and administrative termination evidence.

## Limited-memory Hessian diagnostic

Two separate frozen-state probes at the prior fixed/current (12.9 s) and region+area/current (11.7 s) stops retain the original objective, constraints, adaptive barrier and 250-iteration limit, but use a limited-memory Hessian. Neither is accepted: both reach the iteration limit. Final stationarity maxima are approximately 0.137 and 1.30, respectively. Small primal residuals are insufficient for acceptance. These diagnostic commands are not executed, and the method is not incorporated into recovery.

Reproduce with fresh output folders:

```sh
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_inner_loop_cold_restart.json --scenario team_route --output outputs/cold-restart-matrix/team_route
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_inner_loop_cold_restart.json --scenario smooth_lane_change --output outputs/cold-restart-matrix/smooth_lane_change
.venv/bin/python tools/audit_framing_results.py outputs/cold-restart-matrix/team_route outputs/cold-restart-matrix/smooth_lane_change --output outputs/cold-restart-matrix/audit.json
.venv/bin/python scripts/summarize_cold_restart.py outputs/cold-restart-matrix
```

Original failed trajectories and frozen-state diagnostics remain saved. Offline physics waits for optimization; successful replay is not real-time performance or a recursive-feasibility guarantee. Outer-region constraints remain soft, so completion must be reported with actual outer violations and visibility quality.

## Completed results

The full matrix completes **13/18 with recovery versus 12/18 without it**. Region/current is the only additional complete condition. Its two accepted recoveries occur at steps 118 and 120. Fixed/delayed recovers at step 114 but stops at 117; the other failed conditions do not recover. There are eight retry attempts: three accepted and five rejected. Across the candidate matrix, 2,948 NLP attempts yield 2,935 applied commands and 13 rejected attempts; rejected commands are never executed.

All nine smooth-route and all three team-route oracle conditions complete. Five team-route CV conditions remain partial: region/delayed 116, fixed/current 129, fixed/delayed 117, region+area/current 117 and region+area/delayed 116 of 180 steps. The recovered region/current has 3.87% whole-box FOV loss and 1.553 m maximum violation of the original outer box, which remains soft. It is not evidence of hard-region compliance.

The original lag/soft-outer benchmark remains 17/18; this same-model improvement does not establish a better general default. Keep recovery opt-in. The fixed and area limited-memory diagnostics also failed, so that method was not added. Next work should address the remaining objective/communication-specific optimization failures and verify any smoother predictor approximation independently before changing the controller.

232 tests pass. The full matrix passes 113,736 audit checks; fresh MuJoCo reintegration verifies all 2,935 applied commands. See [matched comparison](comparison.md), [audit](audit.json) and [validation](validation.json). Source hashes match the final implementation; original physical parameters, objectives and bounds are unchanged.
