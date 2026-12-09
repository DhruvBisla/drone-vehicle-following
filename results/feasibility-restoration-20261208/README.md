# Stopped-state feasibility and optional cold restart

The three current-CV stopping states from the previous adaptive matrix are held fixed. The probes preserve the last executed input, current body angular velocity, yaw-reference memory, car's current state, original constraints and 20-step horizon. Forecasts use current-state CV only. These are conditional cold restarts, not reconstructions of the old warm starts.

| Stopped objective | Stop | Original objective, cold | Feasibility-only | Original objective after feasible start |
|---|---:|---|---|---|
| Region | 11.8 s | Accepted, 51 iterations | Accepted | Accepted, 65 iterations |
| Fixed | 12.9 s | Iteration limit | Accepted | Iteration limit |
| Region + area | 11.7 s | Iteration limit | Accepted | Iteration limit |

Each feasibility-only probe minimizes zero with all original constraints intact. Their large unconstrained soft slacks produce very large original objective values. They are existence witnesses for the prediction constraints, not usable tracking plans. None of the nine diagnostic commands is executed. Failed original-objective restarts are not accepted merely because their primal residual is small. All primal vectors, constraints, multipliers and original objective values are saved; accepted dynamics transitions were recomputed separately with the same predictor.

`cold_restart_on_failure` is a new opt-in controller setting, default false. After one failed normal attempt it discards optimizer guesses, retains the actual last executed input for slew cost and retains all current physical/internal feedback, then retries the unchanged objective and constraints once. Success and residual checks are identical. A failed retry restores the last accepted warm-start memory and stops the run. Recovery logs preserve the primary failure and include total attempt time. Pure feasibility optimization is never used by this controller.

The focused closed-loop experiment covers the three team-route/current-CV objectives plus region/current on the smooth route. This is a four-condition pilot, not a new 18-condition matrix. The frozen numerical implementation and configuration are in `source_snapshot`; the prior implementation used by the stopped-state probes is preserved in the adjacent adaptive archive.

Reproduce a probe from `final_project` using a fresh output directory:

```sh
.venv/bin/python tools/probe_stopped_feasibility.py results/inner-loop-adaptive-20261208/team_route --output outputs/stopped-feasibility
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_inner_loop_cold_restart.json --mode current_state_cv --scenario team_route --output outputs/cold-restart/team
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_inner_loop_cold_restart.json --mode current_state_cv --controller framing_region --scenario smooth_lane_change --output outputs/cold-restart/smooth
```

## Completed closed-loop pilot

| Condition | Before restart | With restart | Accepted recoveries |
|---|---:|---:|---|
| Team / region / current CV | 118/180 | **180/180** | Steps 118 and 120 |
| Team / fixed / current CV | 129/180 | 129/180 | None; retry rejected |
| Team / region+area / current CV | 117/180 | 117/180 | None; retry rejected |
| Smooth / region / current CV | 180/180 | 180/180 | None needed |

The recovered region run has 3.87% sampled whole-box FOV loss, minimum altitude 4 m and maximum original outer-box violation 1.553 m. Outer bounds remain soft; completion is not hard-region compliance. The normal-path arrays are bitwise identical through the prior 118 commands; the entire smooth-route run is bitwise identical. Only two accepted cold restarts change the region continuation. Both unsuccessful retry records and their primary failures are retained. All four conditions pass 23,668 audit checks and fresh MuJoCo replay of 606 applied commands; 230 tests pass. The candidate remains opt-in, and the other two stopping objectives are unresolved. Offline physics waits for solves: the region median solve is about 252 ms and the largest two-attempt solve is 4.27 s, exceeding the 100 ms control interval.
