# Set-based viewpoint selection with delayed application

4/4 complete; 65,032 independent checks pass over 720 physical input intervals.

## Which objective provides the useful framing tradeoff at 200 ms?

All four complete18s with zero sampled whole-box FOV loss/outer excursion and positive2ms hard-state margins. Area regularization improves lane-change center/area/preferred membership and slightly reduces command variation. On weave it worsens center/area/preferred distance and increases command variation; this adverse outcome persists beyond startup. The execution package supports both finite trajectories, not a universally best objective.

Primary comparisons are between the two objectives within each route under the identical200ms execution package. Both share the relative-velocity regularizer and causal CTRV. Different closed-loop outcomes are not evaluated by a common total optimization objective or a fixed-point tracking error.

| Route | Objective | Duration [s] | Updates | Center RMS | Area relative RMS | Preferred distance RMS [m] | Preferred outside [%] | Whole-box FOV loss [%] | Command-change RMS [m/s³] |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| smooth_lane_change | Region | 18.0 | 89 | 0.0567 | 0.2757 | 0.1208 | 18.7845 | 0.0000 | 0.7913 |
| smooth_lane_change | Region + area | 18.0 | 89 | 0.0374 | 0.1720 | 0.0000 | 0.0000 | 0.0000 | 0.7648 |
| speed_weave | Region | 18.0 | 89 | 0.0991 | 0.2269 | 0.0349 | 4.4199 | 0.0000 | 1.4139 |
| speed_weave | Region + area | 18.0 | 89 | 0.1258 | 0.2458 | 0.0675 | 5.5249 | 0.0000 | 1.5882 |

Camera/region metrics use100ms actual-state samples and the common unguarded body-center local-Jacobian area target0.017493216599137724. The optimizer uses guarded target0.017229992083657594 consistently with its depth guard. Neither area is an exact silhouette. Command change is actual held-input difference per100ms, including zero changes inside a200ms hold; it is not physical jerk.

## Do actual bounds hold during waiting as well as execution?

| Route | Objective | Min altitude margin [m] | Speed margin [m/s] | Roll/pitch margin [deg] | Center-depth margin [m] | Soft outer max excursion [m] |
|---|---|---:|---:|---:|---:|---:|
| smooth_lane_change | Region | 4.3457 | 9.2794 | 28.7528 | 12.2405 | 0.0000 |
| smooth_lane_change | Region + area | 4.3457 | 9.3600 | 29.3423 | 12.2405 | 0.0000 |
| speed_weave | Region | 4.3140 | 9.9362 | 24.5789 | 11.1720 | 0.0000 |
| speed_weave | Region + area | 4.1204 | 9.7261 | 24.7980 | 10.9656 | 0.0000 |

These margins cover each full observed2ms hard-plant replay, separately from20ms waiting-prediction diagnostics. Vehicle-center depth interpolates recorded100ms car positions. Phase margins are in comparison.json: initial hover, pending after first apply, and no pending after first apply. Physical execution continues during pending periods; waiting and execution overlap after bootstrap. No continuous safety/recursive-feasibility guarantee follows.

| Route | Objective | Application position RMS error [m] | Application attitude RMS / max [deg] | Max accepted input-block residual |
|---|---|---:|---:|---:|
| smooth_lane_change | Region | 0.0001376 | 0.00494 / 0.01456 | 1.54e-33 |
| smooth_lane_change | Region + area | 0.0001312 | 0.00495 / 0.01476 | 1.54e-33 |
| speed_weave | Region | 0.0002156 | 0.00793 / 0.02002 | 1.54e-33 |
| speed_weave | Region + area | 0.0002266 | 0.00842 / 0.02282 | 1.54e-33 |

Waiting application errors compare held-input drone prediction against fresh MuJoCo truth. They do not measure car-forecast or hardware error. The q2 block constraints align the planned first action duration with actual application cadence.

## Are differences confined to startup?

| Route | Objective | Window | Center RMS | Area RMS | Preferred distance RMS [m] | Command-change RMS [m/s³] |
|---|---|---|---:|---:|---:|---:|
| smooth_lane_change | Region | full | 0.0567 | 0.2757 | 0.1208 | 0.7913 |
| smooth_lane_change | Region | startup | 0.0464 | 0.0697 | 0.0000 | 1.2083 |
| smooth_lane_change | Region | continuation | 0.0593 | 0.3102 | 0.1369 | 0.6229 |
| smooth_lane_change | Region + area | full | 0.0374 | 0.1720 | 0.0000 | 0.7648 |
| smooth_lane_change | Region + area | startup | 0.0528 | 0.0663 | 0.0000 | 1.2342 |
| smooth_lane_change | Region + area | continuation | 0.0317 | 0.1916 | 0.0000 | 0.5629 |
| speed_weave | Region | full | 0.0991 | 0.2269 | 0.0349 | 1.4139 |
| speed_weave | Region | startup | 0.1039 | 0.1723 | 0.0000 | 1.4310 |
| speed_weave | Region | continuation | 0.0977 | 0.2402 | 0.0395 | 1.4089 |
| speed_weave | Region + area | full | 0.1258 | 0.2458 | 0.0675 | 1.5882 |
| speed_weave | Region + area | startup | 0.1104 | 0.1623 | 0.0000 | 1.4642 |
| speed_weave | Region + area | continuation | 0.1298 | 0.2648 | 0.0765 | 1.6218 |

Frozen windows: full0..18,startup0<=t<4,continuation4<=t<=18; continuation is not steady state. Pair windows use common physical coverage; full observed coverage is reported separately.

## Context: what changes when the execution package is introduced?

| Route | Objective | Shared duration [s] | Center RMS0ms / package200ms | Area RMS0ms / package200ms | Command-change RMS0ms / package200ms |
|---|---|---:|---:|---:|---:|
| smooth_lane_change | Region | 18.0 | 0.0475 / 0.0567 | 0.2589 / 0.2757 | 0.7150 / 0.7913 |
| smooth_lane_change | Region + area | 18.0 | 0.0328 / 0.0374 | 0.1407 / 0.1720 | 0.7063 / 0.7648 |
| speed_weave | Region | 18.0 | 0.0851 / 0.0991 | 0.1963 / 0.2269 | 1.1282 / 1.4139 |
| speed_weave | Region + area | 18.0 | 0.1072 / 0.1258 | 0.2052 / 0.2458 | 1.1530 / 1.5882 |

This is package context only: prescribed computation latency,control update period and input-block feasible subset all change. It cannot identify an isolated latency effect. The former six-case archive remains unchanged.

## Numerical costs and runtime

| Route | Objective | Mean preferred cost | Relative-velocity cost | Center cost | Area cost |
|---|---|---:|---:|---:|---:|
| smooth_lane_change | Region | 0.12038 | 0.42871 | 0.10414 | 0.00000 |
| smooth_lane_change | Region + area | 0.00000 | 0.31786 | 0.04386 | 0.64974 |
| speed_weave | Region | 0.03327 | 1.49655 | 0.35314 | 0.00000 |
| speed_weave | Region + area | 0.07927 | 1.51509 | 0.50697 | 1.39020 |

These independently reconstructed accepted-horizon costs include terminal factors and optimized slacks, not realized cumulative costs. Different objectives have different meanings; total costs are not used to rank them. Adding area weight does not guarantee lower closed-loop physical area error.

| Route | Objective | Solve median / p95 / max [ms] | Above nominal100ms [%] | Above prescribed200ms [%] |
|---|---|---:|---:|---:|
| smooth_lane_change | Region | 223.9 / 443.3 / 3086.1 | 100.0 | 96.6 |
| smooth_lane_change | Region + area | 216.3 / 379.7 / 3065.8 | 100.0 | 98.9 |
| speed_weave | Region | 225.0 / 386.3 / 3100.0 | 100.0 | 91.0 |
| speed_weave | Region + area | 224.8 / 371.7 / 3051.2 | 100.0 | 96.6 |

Two offline route workers ran concurrently. Solver walltime excludes wrapper overhead and is machine/load dependent. Comparing walltime against100/200ms is descriptive; the simulation injects prescribed delay independently and does not demonstrate real-time deadlines. Communication is ideal immediate100ms,zero loss. Pending plans use frozen submission data,including the bootstrapzero rate only for the first packet.

The four conditions exhaust this bounded follow-up. No weight adjustment,otherdelay,newroute,default switch or additional mechanism is justified automatically. Actual trajectories drive the figures and any later demo; prediction plans are distinct. Course conclusions must retain preferred/outer excursions,partial runs,physical margins and adverse framing tradeoffs.
