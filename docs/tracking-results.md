# Communication and rigid-body tracking results

Recorded December 8, 2026. These are numerical experiments on an illustrative plant, not hardware validation. The original baseline archive is preserved separately in `results/baseline-20261208/`.

## Experimental comparison

The source revision is `4cfd73ad3ca2954781333dc8a67394d408279c95`. The team-route run started with a clean tree; presentation edits were present at held-out start, but numerical source hashes are identical. The archive contains 36 trials: 28 completed 180 steps; eight original-baseline rigid-body trials stopped after seven steps. A stopped run is not evidence of safe operation after termination.

- Original team formulation: unchanged cost, model, and weights, without retuning for MuJoCo.
- Yaw-only candidate: new normalized reference/image/smoothness costs and coupled tilt/speed limits, with double-integrator prediction.
- Attitude-aware candidate: the same new costs and limits, with a fitted first-order roll/pitch model and full-attitude camera transform.

The model ablation helps isolate attitude prediction. Comparing either new controller to the original changes several design choices and is not an optimized-controller ranking. All candidate weights were fixed before evaluating the analytic smooth-lane-change route.

Communication: 5 Hz publication, 0.2 s fixed delay, 10% Bernoulli loss, seed 7; source states are exact and clocks synchronized. Step zero is an explicit lossless, delay-free bootstrap. Shared CTRV packets are 3-second predictions computed from current velocity and past/current heading, not intended route plans. The receiver age-compensates stale state messages and logs any extrapolation beyond a received finite horizon.

## Completed rigid-body runs

Distances below use the ground-reference point and 8 m desired standoff. Both FOV percentages are fractions of all 181 sampled states. Box visibility checks all eight corners of a 4 × 1.8 × 1.5 m car bounding box, without occlusion. It is not the same metric as target-point visibility.

| Route | Controller | Information | Steps | Standoff RMSE [m] | Point outside FOV | Box outside FOV |
|---|---|---|---:|---:|---:|---:|
| team_route | New cost, yaw only | current_state_cv | 180 | 0.643 | 9.9% | 44.8% |
| team_route | New cost, yaw only | delayed_state_cv | 180 | 0.901 | 11.6% | 50.8% |
| team_route | New cost, yaw only | shared_ctrv | 180 | 0.921 | 14.9% | 47.0% |
| team_route | New cost, yaw only | perfect_lookahead | 180 | 0.443 | 3.3% | 37.0% |
| team_route | Attitude-aware | current_state_cv | 180 | 1.426 | 0.0% | 50.8% |
| team_route | Attitude-aware | delayed_state_cv | 180 | 1.951 | 3.9% | 60.2% |
| team_route | Attitude-aware | shared_ctrv | 180 | 2.200 | 1.1% | 65.2% |
| team_route | Attitude-aware | perfect_lookahead | 180 | 0.545 | 0.0% | 19.3% |
| smooth_lane_change | New cost, yaw only | current_state_cv | 180 | 0.426 | 0.6% | 5.5% |
| smooth_lane_change | New cost, yaw only | delayed_state_cv | 180 | 0.430 | 0.6% | 6.6% |
| smooth_lane_change | New cost, yaw only | shared_ctrv | 180 | 0.429 | 0.6% | 5.0% |
| smooth_lane_change | New cost, yaw only | perfect_lookahead | 180 | 0.423 | 1.7% | 6.6% |
| smooth_lane_change | Attitude-aware | current_state_cv | 180 | 0.487 | 0.0% | 2.2% |
| smooth_lane_change | Attitude-aware | delayed_state_cv | 180 | 0.498 | 0.0% | 2.2% |
| smooth_lane_change | Attitude-aware | shared_ctrv | 180 | 0.492 | 0.0% | 2.2% |
| smooth_lane_change | Attitude-aware | perfect_lookahead | 180 | 0.471 | 0.0% | 2.8% |

## Interpretation and failures

The attitude-aware controller reduces point-framing failures in these runs, but generally increases distance error relative to the yaw-only candidate. Causal shared predictions are not uniformly better than delayed CV; route transitions violate the constant-turn/constant-speed assumption. The car box can be partly outside the image even when its ground-reference point is visible. No full-vehicle visibility guarantee is claimed. The attitude-aware controller also violates the realized 4 m separation buffer in 7.73% of team-route delayed-CV samples and 4.97% of shared-CTRV samples. These are soft-constraint failures, not safe completed runs.

The original team controller completes its double-integrator comparisons but stops at 0.7 s on the rigid-body plant in all tested information modes. Its initial simultaneous large horizontal and downward acceleration commands cause pronounced tilt and downward velocity; the subsequent altitude-constrained optimization reports infeasibility. No failed-solve debug action is applied. This is evidence of a mismatch for the unchanged imported configuration, not proof that the original formulation cannot be retuned.

## Prediction evaluation with equal coverage

Communication prediction errors are also computed over every source timestamp and the full horizon, independently of whether a controller stops. This avoids comparing prediction RMSE on a 0.7-second partial run to an 18-second completed run.

| Route | Information | Horizon-wide position RMSE [m] | 2 s terminal RMSE [m] | Maximum packet age [s] |
|---|---|---:|---:|---:|
| team_route | current_state_cv | 1.830 | 3.927 | 0.0 |
| team_route | delayed_state_cv | 2.550 | 5.121 | 0.7 |
| team_route | shared_ctrv | 1.780 | 3.653 | 0.7 |
| team_route | perfect_lookahead | 0.000 | 0.000 | 0.0 |
| smooth_lane_change | current_state_cv | 0.532 | 1.139 | 0.0 |
| smooth_lane_change | delayed_state_cv | 0.726 | 1.460 | 0.7 |
| smooth_lane_change | shared_ctrv | 0.334 | 0.741 | 0.7 |
| smooth_lane_change | perfect_lookahead | 0.000 | 0.000 | 0.0 |

## Reproduction and evidence

```sh
.venv/bin/python scripts/run_tracking_experiment.py --output outputs/team-route
.venv/bin/python scripts/run_tracking_experiment.py --plant mujoco_rigid_body --scenario smooth_lane_change --output outputs/held-out
.venv/bin/python scripts/identify_attitude.py
```

- [Team route archive](../results/tracking-20261208/team_route/summary.json): 24 combinations of controller, plant and information.
- [Held-out archive](../results/tracking-20261208/smooth_lane_change/summary.json): 12 rigid-body combinations, same weights.
- [Attitude identification](../results/tracking-20261208/attitude_identification/summary.json): 1 m/s² single-axis steps, 2 ms samples, fixed-gain first-order fit over 0–1 s; tau = 0.182514 s, angle RMSE = 0.006137 rad. This approximates a second-order simulated loop.
- Archives include raw states, commands, predictions, quaternion poses, point/box projections, solver/channel/plant diagnostics and source hashes.

Timing records cover optimization and solution validation, not the whole control stack. They were collected in a normal shared desktop session, not an isolated real-time benchmark; presentation rendering overlapped part of the held-out run. Do not infer a worst-case deadline guarantee or rank runtime from these samples.

Native MuJoCo graphics remains unverified in this execution session. The website GIF is a Matplotlib geometric replay of verified recorded states. Camera statistics use the configured analytical 70° × 45° field of view; the optional native viewer has its own viewport-dependent render frustum.

Further work: whole-car image/framing objectives, broader routes and packet-loss seeds, prediction uncertainty, sensitivity to identified lag and plant parameters, actuator calibration, occlusion/perception, and justified terminal design.
