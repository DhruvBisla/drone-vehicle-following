# Preliminary closed-loop comparison

The checked runner adapts Yankang Liu's existing MPC formulation and keeps its original model, cost weights and scenario. This is an initial numerical baseline, not higher-fidelity quadrotor validation or a general performance claim.

Run from the repository root:

```sh
.venv/bin/python scripts/run_comparison.py
```

A new timestamped `outputs/` directory preserves each run. To choose a name, pass `--output outputs/my-comparison`; existing nonempty directories are rejected. Each directory contains state/input/prediction arrays, per-solve diagnostics, exact configuration, source hashes, package versions, metrics, and PDF/PNG figures.

## Protocol

Both modes use the same 18-second car trajectory, initial drone state, N=20 horizon, dt=0.1 s, weights and constraints. The scenario includes acceleration, a left turn, braking, a right arc and final cruising. The plant is the same double-integrator/yaw model used by the controller. State information is exact.

- **Current-state CV:** receives only the current car state through the ideal V2V snapshot interface, then predicts constant velocity and heading.
- **Perfect lookahead:** accesses actual future scenario states. This is an ideal/oracle information condition, not a realistic noisy communicated plan and not a general definition of V2V.

## Archived evidence

The checked-in [run manifest](../results/baseline-20261208/summary.json) records code revision `28b1b85`, a clean working tree and file hashes. The [run directory](../results/baseline-20261208/) includes states, inputs, predictions, solver diagnostics and figures. This committed-source rerun reproduces the tracking metrics below; timing remains machine/run dependent.

![Baseline comparison](../results/baseline-20261208/comparison.png)

## Initial observations

Both runs completed 180 accepted solves. Every solution passed finite-value and constraint-residual checks before its first action was applied. No failed/debug iterate was used.

| Metric | Current-state CV | Perfect lookahead |
| --- | ---: | ---: |
| Standoff RMSE (m) | 0.3098 | 0.3072 |
| Image-center RMS (normalized coordinates) | 0.1051 | 0.09134 |
| Heading-error RMS (rad) | 0.2616 | 0.6940 |
| Minimum realized distance (m) | 7.937 | 7.948 |
| Failed solves | 0 / 180 | 0 / 180 |
| Out-of-physical-FoV sample fraction | 0 | 0 |

Lookahead reduced the aggregate image-centering error in this scenario but increased car-heading error. It is not uniformly better across metrics. These figures include the initial transient and are based on one deterministic scenario, without statistical repetitions or retuning.

The positive optical-depth and field-of-view checks evaluate the car reference point, not its full silhouette or occlusion. Realized distance/altitude violations are evaluated independently of the optimizer's slack variables. Predicted-horizon distance, FoV and depth slacks are logged separately with their different units. Tiny negative slack values within solver tolerance are retained as numerical evidence rather than silently rounded to an exact feasibility claim.

## Scope still missing from the proposal

The preserved team formulation uses a scalar 3D standoff objective, image-center penalty, car-heading alignment and relative-velocity matching. It has no hard speed bound, explicit image-size cost, fixed relative-offset cost or acceleration-change penalty. Jerk is an evaluation metric, not currently an optimized term. Limits are illustrative; no physical drone has been tested.

The controller uses soft distance and visibility constraints. Successful runs do not establish collision avoidance, recursive feasibility or stability. It remains important to test harder maneuvers, failure cases, parameter sensitivity, prediction errors and plant mismatch.
