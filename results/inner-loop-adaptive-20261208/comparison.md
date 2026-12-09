# IPOPT barrier-strategy comparison with the same inner-loop MPC

Completed requested runs: monotone 12/18; adaptive 12/18.

Both variants use the same 13-state predictor with five integration substeps, current angular-velocity/yaw-reference feedback, soft outer region, objectives, constraints, physical plant, initial conditions and communication realization. The declared configuration difference is `tracking_mpc.solver_mu_strategy`. Both retain the existing exact-Hessian formulation and success/residual gate; no rejected command is executed.

## Common-prefix quality comparisons

M = monotone; A = adaptive. Metrics use each pair’s shorter observed duration, including initialization. Completion and unsuccessful solver stops are reported separately. An archive with a partial experiment matrix is rejected. External/administrative interruptions, including `NonIpopt_Exception_Thrown` and explicit nonexperimental termination annotations, are rejected rather than counted as solver-failure evidence.

| Route | Objective | Information | M steps | A steps | Common duration [s] | Box outside M / A [%] | Preferred-region RMS M / A [m] | Area error RMS M / A |
|---|---|---|---:|---:|---:|---:|---:|---:|
| team_route | Fixed reference | Current CV | 129/180 | 129/180 | 12.9 | 8.5 / 8.5 | 0.738 / 0.738 | 1.127 / 1.127 |
| team_route | Fixed reference | Delayed CV | 124/180 | 114/180 | 11.4 | 0.0 / 0.0 | 1.225 / 1.225 | 0.450 / 0.450 |
| team_route | Fixed reference | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.291 / 0.291 | 0.198 / 0.198 |
| team_route | Region | Current CV | 114/180 | 118/180 | 11.4 | 0.0 / 0.0 | 0.750 / 0.750 | 0.584 / 0.584 |
| team_route | Region | Delayed CV | 111/180 | 116/180 | 11.1 | 0.0 / 0.0 | 0.795 / 0.795 | 0.388 / 0.388 |
| team_route | Region | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.308 / 0.308 | 0.295 / 0.295 |
| team_route | Region + area | Current CV | 119/180 | 117/180 | 11.7 | 0.0 / 0.0 | 0.760 / 0.760 | 0.809 / 0.809 |
| team_route | Region + area | Delayed CV | 116/180 | 116/180 | 11.6 | 0.0 / 0.0 | 0.832 / 0.832 | 0.414 / 0.414 |
| team_route | Region + area | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.307 / 0.307 | 0.281 / 0.281 |
| smooth_lane_change | Fixed reference | Current CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.295 / 0.295 | 0.174 / 0.174 |
| smooth_lane_change | Fixed reference | Delayed CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.295 / 0.295 | 0.176 / 0.176 |
| smooth_lane_change | Fixed reference | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.293 / 0.293 | 0.171 / 0.171 |
| smooth_lane_change | Region | Current CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.313 / 0.313 | 0.586 / 0.586 |
| smooth_lane_change | Region | Delayed CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.313 / 0.313 | 0.472 / 0.472 |
| smooth_lane_change | Region | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.312 / 0.312 | 0.729 / 0.729 |
| smooth_lane_change | Region + area | Current CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.314 / 0.314 | 0.241 / 0.241 |
| smooth_lane_change | Region + area | Delayed CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.313 / 0.313 | 0.239 / 0.239 |
| smooth_lane_change | Region + area | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.312 / 0.312 | 0.230 / 0.230 |

## Full observed coverage and one-step errors

Every row uses that strategy’s own trajectory and commands, with its own observed duration. The predictor is identical, but solver choices can lead to different trajectories; these errors are therefore not a controlled predictor benchmark on common inputs. One-step errors compare saved prediction stage 1 with the next actual state. Position/velocity metrics are vector-norm RMSE; yaw is wrapped.

| Route | Objective | Information | Strategy | Steps | Last failure | Box outside [%] | Min altitude [m] | Max outer distance [m] | Velocity error RMS [m/s] | Yaw error RMS [deg] | Solve p95 [ms] |
|---|---|---|---|---:|---|---:|---:|---:|---:|---:|---:|
| team_route | Region | Current CV | monotone | 114/180 | Maximum_Iterations_Exceeded | 0.0 | 4.000 | 0.000 | 0.00033 | 0.0110 | 433.9 |
| team_route | Region | Delayed CV | monotone | 111/180 | Maximum_Iterations_Exceeded | 0.0 | 4.000 | 0.000 | 0.00013 | 0.0031 | 323.2 |
| team_route | Region | Oracle | monotone | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00014 | 0.0028 | 309.7 |
| team_route | Fixed reference | Current CV | monotone | 129/180 | Maximum_Iterations_Exceeded | 8.5 | 3.796 | 0.000 | 0.00035 | 0.0039 | 554.6 |
| team_route | Fixed reference | Delayed CV | monotone | 124/180 | Maximum_Iterations_Exceeded | 8.0 | 3.813 | 0.000 | 0.00041 | 0.0041 | 578.7 |
| team_route | Fixed reference | Oracle | monotone | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00024 | 0.0036 | 244.2 |
| team_route | Region + area | Current CV | monotone | 119/180 | Maximum_Iterations_Exceeded | 0.0 | 4.000 | 0.000 | 0.00056 | 0.0113 | 402.2 |
| team_route | Region + area | Delayed CV | monotone | 116/180 | Maximum_Iterations_Exceeded | 0.0 | 4.000 | 0.000 | 0.00031 | 0.0071 | 368.0 |
| team_route | Region + area | Oracle | monotone | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00014 | 0.0029 | 334.7 |
| team_route | Region | Current CV | adaptive | 118/180 | Maximum_Iterations_Exceeded | 1.7 | 4.000 | 0.000 | 0.00047 | 0.0125 | 542.3 |
| team_route | Region | Delayed CV | adaptive | 116/180 | Maximum_Iterations_Exceeded | 0.0 | 4.000 | 0.000 | 0.00026 | 0.0058 | 399.1 |
| team_route | Region | Oracle | adaptive | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00014 | 0.0028 | 266.9 |
| team_route | Fixed reference | Current CV | adaptive | 129/180 | Maximum_Iterations_Exceeded | 8.5 | 3.796 | 0.000 | 0.00035 | 0.0039 | 601.1 |
| team_route | Fixed reference | Delayed CV | adaptive | 114/180 | Maximum_Iterations_Exceeded | 0.0 | 4.000 | 0.000 | 0.00031 | 0.0043 | 374.9 |
| team_route | Fixed reference | Oracle | adaptive | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00024 | 0.0036 | 164.8 |
| team_route | Region + area | Current CV | adaptive | 117/180 | Maximum_Iterations_Exceeded | 0.0 | 4.000 | 0.000 | 0.00055 | 0.0100 | 444.1 |
| team_route | Region + area | Delayed CV | adaptive | 116/180 | Maximum_Iterations_Exceeded | 0.0 | 4.000 | 0.000 | 0.00031 | 0.0071 | 486.0 |
| team_route | Region + area | Oracle | adaptive | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00014 | 0.0029 | 423.8 |
| smooth_lane_change | Region | Current CV | monotone | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00003 | 0.0011 | 343.4 |
| smooth_lane_change | Region | Delayed CV | monotone | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00003 | 0.0012 | 341.4 |
| smooth_lane_change | Region | Oracle | monotone | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00006 | 0.0022 | 333.6 |
| smooth_lane_change | Fixed reference | Current CV | monotone | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00020 | 0.0021 | 154.6 |
| smooth_lane_change | Fixed reference | Delayed CV | monotone | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00020 | 0.0022 | 152.6 |
| smooth_lane_change | Fixed reference | Oracle | monotone | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00015 | 0.0018 | 152.8 |
| smooth_lane_change | Region + area | Current CV | monotone | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00005 | 0.0010 | 331.4 |
| smooth_lane_change | Region + area | Delayed CV | monotone | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00005 | 0.0011 | 307.0 |
| smooth_lane_change | Region + area | Oracle | monotone | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00007 | 0.0018 | 314.0 |
| smooth_lane_change | Region | Current CV | adaptive | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00003 | 0.0011 | 590.8 |
| smooth_lane_change | Region | Delayed CV | adaptive | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00003 | 0.0012 | 519.0 |
| smooth_lane_change | Region | Oracle | adaptive | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00006 | 0.0022 | 466.1 |
| smooth_lane_change | Fixed reference | Current CV | adaptive | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00020 | 0.0021 | 123.2 |
| smooth_lane_change | Fixed reference | Delayed CV | adaptive | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00020 | 0.0022 | 122.4 |
| smooth_lane_change | Fixed reference | Oracle | adaptive | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00015 | 0.0018 | 122.3 |
| smooth_lane_change | Region + area | Current CV | adaptive | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00005 | 0.0010 | 252.3 |
| smooth_lane_change | Region + area | Delayed CV | adaptive | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00005 | 0.0011 | 234.7 |
| smooth_lane_change | Region + area | Oracle | adaptive | 180/180 | none | 0.0 | 4.000 | 0.000 | 0.00007 | 0.0018 | 219.3 |

## Verification and limits

Configurations match after removing description/mu strategy and sorting condition lists. The physical XML/plant, communication, scenarios, state contract, target geometry, inner-loop predictor source and dependency lock match by hash. Communication NPZ arrays match bitwise. All runs retain 13-state predictions and current body-omega/yaw-reference initialization; applied commands match the first saved predicted controls.

Model-related source differences are listed explicitly. Hash comparison does not prove line-level semantic equivalence. Graph-expansion and solver implementation details may differ across historical source snapshots; independent graph-equivalence evidence is needed for that claim.

Solver timing is descriptive on a shared machine and may include a rejected final attempt. It is not a causal speed comparison: workloads, source graph representation, concurrent load and executed coverage can differ. Physics waits for optimization, so these results do not establish real-time feasibility or computation-delay robustness. Finite-matrix completion does not establish recursive feasibility or physical safety.

Monotone archive: `/Users/yyc/Documents/Berkeley/Fall_2026/me_c231a/final_project/results/inner-loop-20261208`. Adaptive archive: `results/inner-loop-adaptive-20261208`.

Outputs: `comparison.json/.csv/.md`, `runs.csv`, `completion.png/.pdf`, and `region-current-trajectories.png/.pdf`. The key trajectory figure never extends a stopped run and reports yaw prediction error at its target sample time.
