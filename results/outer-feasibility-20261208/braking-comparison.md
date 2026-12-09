# Vertical braking reserve after softening the outer region

Completed requested runs: soft outer 17/18; soft outer + braking reserve 17/18.

Each pair shares the soft outer-region settings and all other configuration except the new vertical reserve. The guarded controller enforces

`margin = z - 2 m - buffer - smooth_down(vz)^2 / (2 * deceleration) >= 0`,

where `smooth_down(vz) = 0.5 * (sqrt(vz^2 + 0.01^2) - vz)`, buffer = 0.5 m, and deceleration = 3 m/s². This is a heuristic prediction constraint, not a measured available braking capability or a safety guarantee.

The same margin is evaluated **post hoc** on the soft baseline; that controller did not enforce it. Realized margin includes initialization and uses world altitude and vertical speed. Physical realization can differ from accepted MPC predictions.

## Common-prefix quality comparisons

B = soft outer baseline; G = soft outer + braking guard. Pairwise metrics use the shorter observed duration, including initialization. Completion counts and step columns retain failures rather than silently comparing partial and full trajectories.

| Route | Objective | Information | B steps | G steps | Common duration [s] | Box outside B / G [%] | Region RMS B / G [m] | Area error RMS B / G | Min margin B / G [m] |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|
| team_route | Fixed reference | Current CV | 180/180 | 180/180 | 18 | 7.7 / 7.7 | 0.671 / 0.668 | 1.330 / 1.327 | 0.418 / 0.418 |
| team_route | Fixed reference | Delayed CV | 180/180 | 180/180 | 18 | 31.5 / 30.4 | 2.957 / 2.509 | 2.646 / 8.990 | 0.306 / 0.306 |
| team_route | Fixed reference | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.291 / 0.291 | 0.200 / 0.200 | 1.500 / 1.500 |
| team_route | Region | Current CV | 164/180 | 159/180 | 15.9 | 25.6 / 25.6 | 1.733 / 1.733 | 14.455 / 14.455 | -0.657 / -0.603 |
| team_route | Region | Delayed CV | 180/180 | 180/180 | 18 | 11.6 / 12.7 | 1.721 / 1.750 | 7.961 / 7.785 | 1.500 / 1.500 |
| team_route | Region | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.307 / 0.307 | 0.318 / 0.318 | 1.500 / 1.500 |
| team_route | Region + area | Current CV | 180/180 | 180/180 | 18 | 4.4 / 4.4 | 1.179 / 1.179 | 1.641 / 1.641 | 1.500 / 1.500 |
| team_route | Region + area | Delayed CV | 180/180 | 180/180 | 18 | 8.8 / 8.8 | 1.322 / 1.322 | 5.640 / 5.640 | 1.500 / 1.500 |
| team_route | Region + area | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.307 / 0.307 | 0.275 / 0.275 | 1.500 / 1.500 |
| smooth_lane_change | Fixed reference | Current CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.295 / 0.295 | 0.175 / 0.175 | 1.500 / 1.500 |
| smooth_lane_change | Fixed reference | Delayed CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.294 / 0.294 | 0.176 / 0.176 | 1.500 / 1.500 |
| smooth_lane_change | Fixed reference | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.293 / 0.293 | 0.171 / 0.171 | 1.500 / 1.500 |
| smooth_lane_change | Region | Current CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.313 / 0.313 | 0.595 / 0.595 | 1.500 / 1.500 |
| smooth_lane_change | Region | Delayed CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.313 / 0.313 | 0.484 / 0.484 | 1.500 / 1.500 |
| smooth_lane_change | Region | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.312 / 0.312 | 0.808 / 0.808 | 1.500 / 1.500 |
| smooth_lane_change | Region + area | Current CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.314 / 0.314 | 0.237 / 0.237 | 1.500 / 1.500 |
| smooth_lane_change | Region + area | Delayed CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.313 / 0.313 | 0.234 / 0.234 | 1.500 / 1.500 |
| smooth_lane_change | Region + area | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.312 / 0.312 | 0.227 / 0.227 | 1.500 / 1.500 |

## Guarded runs over their full observed duration

The following values are per-run observations, not baseline differences. `braking-runs.csv` includes both variants, ground/center separation, per-face outer violation, speed, altitude, depth and descriptive solver timing.

| Route | Objective | Information | Steps | Box outside [%] | Max outer distance [m] | Min altitude [m] | Min vertical speed [m/s] | Min realized margin [m] | Margin below zero [%] | Solve p95 [ms] |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| team_route | Fixed reference | Current CV | 180/180 | 7.7 | 0.000 | 3.767 | -3.294 | 0.418 | 0.0 | 289.3 |
| team_route | Fixed reference | Delayed CV | 180/180 | 30.4 | 0.000 | 3.754 | -3.379 | 0.306 | 0.0 | 436.5 |
| team_route | Fixed reference | Oracle | 180/180 | 0.0 | 0.000 | 4.000 | -0.093 | 1.500 | 0.0 | 153.5 |
| team_route | Region | Current CV | 159/180 | 25.6 | 2.428 | 4.000 | -4.605 | -0.603 | 0.6 | 437.4 |
| team_route | Region | Delayed CV | 180/180 | 12.7 | 2.908 | 4.000 | -3.582 | 1.500 | 0.0 | 475.3 |
| team_route | Region | Oracle | 180/180 | 0.0 | 0.000 | 4.000 | -1.086 | 1.500 | 0.0 | 232.6 |
| team_route | Region + area | Current CV | 180/180 | 4.4 | 0.979 | 4.000 | -1.826 | 1.500 | 0.0 | 285.4 |
| team_route | Region + area | Delayed CV | 180/180 | 8.8 | 1.295 | 4.000 | -2.856 | 1.500 | 0.0 | 359.5 |
| team_route | Region + area | Oracle | 180/180 | 0.0 | 0.000 | 4.000 | -1.230 | 1.500 | 0.0 | 236.8 |
| smooth_lane_change | Fixed reference | Current CV | 180/180 | 0.0 | 0.000 | 4.000 | -0.148 | 1.500 | 0.0 | 99.7 |
| smooth_lane_change | Fixed reference | Delayed CV | 180/180 | 0.0 | 0.000 | 4.000 | -0.140 | 1.500 | 0.0 | 100.0 |
| smooth_lane_change | Fixed reference | Oracle | 180/180 | 0.0 | 0.000 | 4.000 | -0.151 | 1.500 | 0.0 | 94.0 |
| smooth_lane_change | Region | Current CV | 180/180 | 0.0 | 0.000 | 4.000 | -0.296 | 1.500 | 0.0 | 223.1 |
| smooth_lane_change | Region | Delayed CV | 180/180 | 0.0 | 0.000 | 4.000 | -0.259 | 1.500 | 0.0 | 283.5 |
| smooth_lane_change | Region | Oracle | 180/180 | 0.0 | 0.000 | 4.000 | -0.374 | 1.500 | 0.0 | 253.3 |
| smooth_lane_change | Region + area | Current CV | 180/180 | 0.0 | 0.000 | 4.000 | -0.091 | 1.500 | 0.0 | 270.1 |
| smooth_lane_change | Region + area | Delayed CV | 180/180 | 0.0 | 0.000 | 4.000 | -0.100 | 1.500 | 0.0 | 285.3 |
| smooth_lane_change | Region + area | Oracle | 180/180 | 0.0 | 0.000 | 4.000 | -0.141 | 1.500 | 0.0 | 240.7 |

Margin violations use `< -1e-5 m`. The margin is a world-altitude heuristic; outer-region distances remain car-center-frame measurements. These are distinct constraints and should not be interpreted as interchangeable safety tests.

Source hashes intentionally differ where the optional guard and diagnostics were implemented. The report checks matching configuration, communication histories and unchanged numerical files outside the declared implementation files; this does not substitute for a code review or regression test.

Simulation waits for optimization. Shared-desktop solver timing is descriptive and does not establish real-time or compute-delay robustness. No recursive-feasibility guarantee follows from completing this finite experiment matrix.

The original hard/soft report is preserved. New files are `braking-comparison.json`, `braking-comparison.csv`, `braking-runs.csv`, and `braking-trajectories.png/.pdf`. The figure focuses on the region/current-state-CV condition that still failed under soft outer alone.
