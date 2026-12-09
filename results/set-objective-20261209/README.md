# Set-based viewpoint selection — frozen six-case evidence

The shared 13-state predictor describes drone/rigid-camera motion. This study changes the objective that chooses a control trajectory and thus a viewpoint. It compares a newly matched fixed objective, preferred region, and preferred region plus area; all three use the same car-frame relative-motion regularizer and causal CTRV vehicle forecast. Older fixed-shot results are context, not substitutes for this set-objective comparison.

All six complete 18 s. Region improves image centering and reduces command variation on both routes, at the cost of larger image-area error than fixed. Area regularization helps lane-change but slightly worsens weave center/area; no universally dominant objective is established. All sampled 2 ms actual hard-state margins are positive, FOV loss and soft outer departure are zero. Preferred region is soft: lane-change region exceeds its preferred rear boundary at 26/181 samples (14.2–16.7 s inclusive), max 0.22697 m. This is not hidden as a physical bound violation or a guarantee of set membership.

- [Question-oriented comparison](comparison.md), [machine-readable metrics](comparison.json).
- [Viewpoint selection](viewpoints.png) / [vector PDF](viewpoints.pdf): common axes, actual trajectories, initial/fixed point, preferred/outer soft boxes; insets show the same complete trajectories.
- [Framing and command variation](framing.png) / [vector PDF](framing.pdf): shared windows and common area reference, including adverse outcomes.
- [Frozen protocol](protocol.json), [readable formulation](../../docs/set-objective-study.md).
- [Independent audit](audit.json), [validation](validation.json), [matched initialization/forecast/area checks](matched-consistency.json).
- [Test log](tests.log), [preflight](preflight.log), [analysis provenance](analysis-manifest.json).

## Reproduction

From `final_project/`, use the existing `.venv`:

```sh
.venv/bin/python -m pytest -q
.venv/bin/python scripts/run_set_objective_study.py --output results/set-objective-reproduction --prepare
.venv/bin/python scripts/run_set_objective_study.py --output results/set-objective-reproduction --route smooth_lane_change --mode fixed
.venv/bin/python scripts/run_set_objective_study.py --output results/set-objective-reproduction --route smooth_lane_change --mode region
.venv/bin/python scripts/run_set_objective_study.py --output results/set-objective-reproduction --route smooth_lane_change --mode region_area
.venv/bin/python scripts/run_set_objective_study.py --output results/set-objective-reproduction --route speed_weave --mode fixed
.venv/bin/python scripts/run_set_objective_study.py --output results/set-objective-reproduction --route speed_weave --mode region
.venv/bin/python scripts/run_set_objective_study.py --output results/set-objective-reproduction --route speed_weave --mode region_area
.venv/bin/python tools/audit_set_objective.py results/set-objective-reproduction
.venv/bin/python scripts/summarize_set_objective.py results/set-objective-reproduction
```

Preparation refuses to overwrite an archive. Each execution refuses to overwrite a case. Exit code 2 means an explicitly saved incomplete run, not a missing result. The six original records were run with two route workers, modes sequential per route; brief tests also ran concurrently. Solver walltimes include contention, exclude wrapper overhead, and are not real-time claims. Prescribed computation latency is zero, not measured solve time.

`protocol.json` hashes all numerical sources and prior evidence; `source_snapshot/` preserves them. `analysis-manifest.json` and `analysis_snapshot/` cover audit/tests/plotting/docs separately. No original default/source/archive was overwritten. An additional cold-retry test initially created a malformed injected `SolveFailure` without its required reason field; `audit-tests.log` preserves that test-fixture error. Only the test was corrected; `audit-tests-corrected.log` passes 19 tests, and the full suite passes 353. No numerical result was rerun or tuned to address this test error.

## What is independently checked

143,604 checks cover all six records and 1,080 input intervals. Fresh MuJoCo reintegration performs 54,000 physical steps at 2 ms. Forecasts are independently rebuilt from current/previous received observations; actual initial/held/slew inputs and absolute timestamps are checked. Every accepted plan's relative-rate residual, complete objective (all ten components, terminal factors, actual optimized slacks), stage visibility/slack constraints, physical state/input bounds and dynamics recurrence are checked. Maximum objective discrepancy is 2.85e-14. Sampled actual altitude/speed/roll-pitch/center-depth margins are all positive; hard actuator limits hold and contacts are zero.

Within each route, initial state/attitude/omega/yaw memory, entire vehicle forecast arrays, communication records and common area references are identical across objectives. Guarded objective area reference is 0.017229992083657594; unguarded evaluation reference is 0.017493216599137724. Both use the body center (ground message +0.75 m), the same 25° camera and ellipsoid axes. They are local-Jacobian approximations, not exact silhouettes. Adding an area cost does not guarantee a better realized closed-loop area metric, and cross-objective total costs are not a common ranking score.

Effective communication is causal CTRV, publish every 100 ms, delay0/drop0; the first estimated turn rate is zero. Original config communication fields are retained for provenance but overridden by the injected channel. Source history equals received history only under these ideal conditions. No future truth enters the controller. Noisy/delayed communication, hardware identification, real-time operation and continuous safety are outside this study.

## Saved-state schema

Each `<route>/<mode>/trajectory.npz` contains 181 physical state samples and 180 inputs at 100 ms: `drone`, `car`, `quaternion_wxyz`, `euler_rpy_rad`, `angular_velocity_body_rad_s`, `yaw_reference_rad`, `inputs`. `framing_relative_position`, `framing_center_uv`, `framing_center_depth`, `framing_ellipsoid_area`, `car_corner_uv/depth` and `selected_bearing_rad` are actual-state geometry. Bearing is descriptive; there is no requested fixed shot for the set controllers.

`drone_predictions` shape (180,13,21), `control_predictions` (180,4,20), and `car_predictions` (180,21,7) are predicted plans, not actual motion. `future_car_truth` is evaluation-only. Solve/apply/plan-origin steps coincide at 0…179 for this zero-latency study. `decisions.json` stores the full submitted forecast, its timestamps and the accepted solver's relative velocity parameters/residuals, all optimized slacks and objective value. `case-audit.json` stores independent per-plan objective components and actual margin summaries; `physics-audit.npz` contains dense replay evidence.

Numerical work stops at this six-case result pending review of any separately authorized delayed-execution extension. No default switch, weight scan, viewer/site/paper/Slides edit or publication is included.
