# Inner-loop-aware MPC versus prior attitude-lag MPC

Completed requested runs: prior lag 17/18; inner-loop aware 12/18.

Both variants use the same soft outer region, objectives, camera/target geometry, physical plant, command limits, initial state and communication realization. Neither variant has a braking reserve. The candidate changes the predictor to the 13-state inner-loop model with its frozen five substeps, including current body angular velocity and the current persistent yaw-reference state. The prior predictor has nine states and the previously fixed attitude-lag time constant.

## Common-prefix quality comparisons

L = prior lag; I = inner-loop aware. Quality metrics below use the shorter observed duration of each pair, including initialization. Completion is reported separately; stopped trajectories are retained. Oracle means perfect lookahead, not a communication implementation.

| Route | Objective | Information | L steps | I steps | Common duration [s] | Box outside L / I [%] | Preferred-region RMS L / I [m] | Area error RMS L / I |
|---|---|---|---:|---:|---:|---:|---:|---:|
| team_route | Fixed reference | Current CV | 180/180 | 129/180 | 12.9 | 8.5 / 8.5 | 0.737 / 0.738 | 1.152 / 1.127 |
| team_route | Fixed reference | Delayed CV | 180/180 | 124/180 | 12.4 | 8.0 / 8.0 | 1.264 / 1.280 | 1.617 / 1.557 |
| team_route | Fixed reference | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.291 / 0.291 | 0.200 / 0.198 |
| team_route | Region | Current CV | 164/180 | 114/180 | 11.4 | 0.9 / 0.0 | 0.743 / 0.750 | 0.891 / 0.584 |
| team_route | Region | Delayed CV | 180/180 | 111/180 | 11.1 | 0.0 / 0.0 | 0.764 / 0.795 | 0.382 / 0.388 |
| team_route | Region | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.307 / 0.308 | 0.318 / 0.295 |
| team_route | Region + area | Current CV | 180/180 | 119/180 | 11.9 | 0.0 / 0.0 | 0.716 / 0.829 | 1.025 / 0.946 |
| team_route | Region + area | Delayed CV | 180/180 | 116/180 | 11.6 | 0.9 / 0.0 | 0.800 / 0.832 | 0.433 / 0.414 |
| team_route | Region + area | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.307 / 0.307 | 0.275 / 0.281 |
| smooth_lane_change | Fixed reference | Current CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.295 / 0.295 | 0.175 / 0.174 |
| smooth_lane_change | Fixed reference | Delayed CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.294 / 0.295 | 0.176 / 0.176 |
| smooth_lane_change | Fixed reference | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.293 / 0.293 | 0.171 / 0.171 |
| smooth_lane_change | Region | Current CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.313 / 0.313 | 0.595 / 0.586 |
| smooth_lane_change | Region | Delayed CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.313 / 0.313 | 0.484 / 0.472 |
| smooth_lane_change | Region | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.312 / 0.312 | 0.808 / 0.729 |
| smooth_lane_change | Region + area | Current CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.314 / 0.314 | 0.237 / 0.241 |
| smooth_lane_change | Region + area | Delayed CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.313 / 0.313 | 0.234 / 0.239 |
| smooth_lane_change | Region + area | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.312 / 0.312 | 0.227 / 0.230 |

## Full observed coverage, timing and one-step prediction error

Each row below uses that controller’s own executed trajectory and commands. These are not errors on a common state/input sequence: the controllers choose different actions and may cover different durations. Common-prefix versions are also saved in the comparison CSV. Independent predefined-command prediction validation is a separate experiment.

One-step error compares the saved prediction at stage 1 with the next actual MuJoCo state. Position/velocity RMSE are RMS vector norms. Yaw error is wrapped to [-pi,pi]; full attitude error uses the rotation geodesic. Timing includes all attempted solves, including a final rejected solve if present.

| Route | Objective | Information | Model | Steps | Duration [s] | Box outside [%] | Min altitude [m] | Max outer distance [m] | Velocity error RMS [m/s] | Max vertical-velocity error [m/s] | Yaw error RMS [deg] | Solve p95 [ms] |
|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| team_route | Fixed reference | Current CV | lag | 180/180 | 18 | 7.7 | 3.767 | 0.000 | 0.02252 | 0.07549 | 1.7854 | 281.6 |
| team_route | Fixed reference | Delayed CV | lag | 180/180 | 18 | 31.5 | 3.401 | 0.349 | 0.06292 | 0.34144 | 6.8535 | 564.0 |
| team_route | Fixed reference | Oracle | lag | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00567 | 0.00351 | 0.1505 | 172.8 |
| team_route | Region | Current CV | lag | 164/180 | 16.4 | 27.9 | 2.896 | 2.428 | 0.06952 | 0.42845 | 8.0114 | 487.6 |
| team_route | Region | Delayed CV | lag | 180/180 | 18 | 11.6 | 4.000 | 2.896 | 0.04057 | 0.08273 | 3.1893 | 495.3 |
| team_route | Region | Oracle | lag | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00372 | 0.00099 | 0.0797 | 270.1 |
| team_route | Region + area | Current CV | lag | 180/180 | 18 | 4.4 | 4.000 | 0.979 | 0.02579 | 0.05727 | 2.4878 | 344.1 |
| team_route | Region + area | Delayed CV | lag | 180/180 | 18 | 8.8 | 4.000 | 1.295 | 0.03706 | 0.17791 | 2.5293 | 363.8 |
| team_route | Region + area | Oracle | lag | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00373 | 0.00104 | 0.0906 | 258.1 |
| team_route | Region | Current CV | inner_loop | 114/180 | 11.4 | 0.0 | 4.000 | 0.000 | 0.00033 | 0.00059 | 0.0110 | 433.9 |
| team_route | Region | Delayed CV | inner_loop | 111/180 | 11.1 | 0.0 | 4.000 | 0.000 | 0.00013 | 0.00006 | 0.0031 | 323.2 |
| team_route | Region | Oracle | inner_loop | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00014 | 0.00006 | 0.0028 | 309.7 |
| team_route | Fixed reference | Current CV | inner_loop | 129/180 | 12.9 | 8.5 | 3.796 | 0.000 | 0.00035 | 0.00047 | 0.0039 | 554.6 |
| team_route | Fixed reference | Delayed CV | inner_loop | 124/180 | 12.4 | 8.0 | 3.813 | 0.000 | 0.00041 | 0.00045 | 0.0041 | 578.7 |
| team_route | Fixed reference | Oracle | inner_loop | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00024 | 0.00010 | 0.0036 | 244.2 |
| team_route | Region + area | Current CV | inner_loop | 119/180 | 11.9 | 0.0 | 4.000 | 0.000 | 0.00056 | 0.00101 | 0.0113 | 402.2 |
| team_route | Region + area | Delayed CV | inner_loop | 116/180 | 11.6 | 0.0 | 4.000 | 0.000 | 0.00031 | 0.00056 | 0.0071 | 368.0 |
| team_route | Region + area | Oracle | inner_loop | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00014 | 0.00006 | 0.0029 | 334.7 |
| smooth_lane_change | Fixed reference | Current CV | lag | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00456 | 0.00858 | 0.1564 | 111.5 |
| smooth_lane_change | Fixed reference | Delayed CV | lag | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00459 | 0.00858 | 0.1612 | 117.2 |
| smooth_lane_change | Fixed reference | Oracle | lag | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00358 | 0.00530 | 0.0629 | 116.5 |
| smooth_lane_change | Region | Current CV | lag | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00055 | 0.00011 | 0.0553 | 248.0 |
| smooth_lane_change | Region | Delayed CV | lag | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00063 | 0.00011 | 0.0590 | 254.0 |
| smooth_lane_change | Region | Oracle | lag | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00117 | 0.00022 | 0.0504 | 271.0 |
| smooth_lane_change | Region + area | Current CV | lag | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00111 | 0.00063 | 0.0688 | 295.9 |
| smooth_lane_change | Region + area | Delayed CV | lag | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00115 | 0.00063 | 0.0697 | 284.2 |
| smooth_lane_change | Region + area | Oracle | lag | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00133 | 0.00060 | 0.0554 | 236.7 |
| smooth_lane_change | Region | Current CV | inner_loop | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00003 | 0.00000 | 0.0011 | 343.4 |
| smooth_lane_change | Region | Delayed CV | inner_loop | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00003 | 0.00000 | 0.0012 | 341.4 |
| smooth_lane_change | Region | Oracle | inner_loop | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00006 | 0.00001 | 0.0022 | 333.6 |
| smooth_lane_change | Fixed reference | Current CV | inner_loop | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00020 | 0.00021 | 0.0021 | 154.6 |
| smooth_lane_change | Fixed reference | Delayed CV | inner_loop | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00020 | 0.00021 | 0.0022 | 152.6 |
| smooth_lane_change | Fixed reference | Oracle | inner_loop | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00015 | 0.00013 | 0.0018 | 152.8 |
| smooth_lane_change | Region + area | Current CV | inner_loop | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00005 | 0.00002 | 0.0010 | 331.4 |
| smooth_lane_change | Region + area | Delayed CV | inner_loop | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00005 | 0.00002 | 0.0011 | 307.0 |
| smooth_lane_change | Region + area | Oracle | inner_loop | 180/180 | 18 | 0.0 | 4.000 | 0.000 | 0.00007 | 0.00002 | 0.0018 | 314.0 |

## Verification and scope

The physical XML, plant implementation, communication/scenario/state/target-geometry sources and dependency lock match by hash. All configuration outside the predictor selection/substeps matches after normalizing condition-list order. Communication arrays match exactly. Other source differences are listed in `comparison.json`; hash comparison does not prove the changed lines contain only predictor work.

The legacy region/current-state-CV regression reproduces all 164 executed steps bitwise in realized states, inputs, quaternions, drone predictions and car predictions.

This is an offline simulation: physics waits for optimization. Higher accuracy does not establish real-time feasibility, computation-delay robustness, recursive feasibility, or physical safety. The inner-loop state is assumed exactly available in simulation.

Baseline archive: `/Users/yyc/Documents/Berkeley/Fall_2026/me_c231a/final_project/results/outer-feasibility-20261208/soft`. Outputs: `comparison.json/.csv/.md`, `runs.csv`, `completion.png/.pdf`, `common-prefix-quality.png/.pdf`, and `region-current-trajectories.png/.pdf`. Every figure retains partial-run coverage.
