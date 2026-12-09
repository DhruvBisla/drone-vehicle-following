# Vertical braking reserve comparison

Completed requested runs: Soft outer + hard reserve 17/18; Soft outer + penalized reserve 17/18.

Each pair shares the soft outer-region policy and all configuration outside the declared reserve settings. The reserve is

`margin = z - 2 m - buffer - smooth_down(vz)^2 / (2 * deceleration)`,

where `smooth_down(vz) = 0.5 * (sqrt(vz^2 + 0.01^2) - vz)`, buffer = 0.5 m, and deceleration = 3 m/s². These are heuristic design values, not measured available braking capability.

The baseline enforces `margin >= 0`. The candidate instead enforces `margin + zeta >= 0`, `zeta >= 0`, with one slack per predicted stage, a 1 m normalization and penalty `1000 * (zeta + zeta^2)` per stage. The original physical altitude floor `z >= 2 m` remains hard. A negative realized or predicted raw margin is allowed in the penalized candidate and is reported separately from its relaxed-constraint residual.

Realized margins include initialization and use world altitude and vertical speed. Physical realization can differ from accepted MPC predictions. Neither a hard heuristic reserve nor a penalized reserve establishes safety or recursive feasibility.

## Common-prefix quality comparisons

B = Soft outer + hard reserve; C = Soft outer + penalized reserve. Quality metrics use the shorter observed duration, including initialization. Completion and step columns retain partial runs.

| Route | Objective | Information | B steps | C steps | Common duration [s] | Box outside B / C [%] | Region RMS B / C [m] | Area error RMS B / C | Min margin B / C [m] |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|
| team_route | Fixed reference | Current CV | 180/180 | 180/180 | 18 | 7.7 / 23.2 | 0.668 / 1.950 | 1.327 / 1.752 | 0.418 / 0.418 |
| team_route | Fixed reference | Delayed CV | 180/180 | 180/180 | 18 | 30.4 / 30.4 | 2.509 / 2.509 | 8.990 / 8.990 | 0.306 / 0.306 |
| team_route | Fixed reference | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.291 / 0.291 | 0.200 / 0.200 | 1.500 / 1.500 |
| team_route | Region | Current CV | 159/180 | 164/180 | 15.9 | 25.6 / 25.0 | 1.733 / 1.732 | 14.455 / 14.588 | -0.603 / -0.501 |
| team_route | Region | Delayed CV | 180/180 | 180/180 | 18 | 12.7 / 11.0 | 1.750 / 1.524 | 7.785 / 4.199 | 1.500 / 0.380 |
| team_route | Region | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.307 / 0.307 | 0.318 / 0.318 | 1.500 / 1.500 |
| team_route | Region + area | Current CV | 180/180 | 180/180 | 18 | 4.4 / 11.6 | 1.179 / 1.639 | 1.641 / 7.138 | 1.500 / 1.500 |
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

## Candidate runs over their full observed duration

These are per-run observations, not baseline differences. `reserve-penalty-runs.csv` includes both variants, ground/center separation, per-face outer violation, speed, altitude, depth, full-horizon maximum reserve slack and solver timing.

| Route | Objective | Information | Steps | Box outside [%] | Max outer distance [m] | Min altitude [m] | Min vertical speed [m/s] | Min realized margin [m] | Margin below zero [%] | Max predicted slack [m] | Solve p95 [ms] |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| team_route | Fixed reference | Current CV | 180/180 | 23.2 | 0.000 | 3.767 | -3.294 | 0.418 | 0.0 | -0.000 | 237.5 |
| team_route | Fixed reference | Delayed CV | 180/180 | 30.4 | 0.000 | 3.754 | -3.379 | 0.306 | 0.0 | -0.000 | 408.7 |
| team_route | Fixed reference | Oracle | 180/180 | 0.0 | 0.000 | 4.000 | -0.093 | 1.500 | 0.0 | -0.000 | 132.6 |
| team_route | Region | Current CV | 164/180 | 27.3 | 2.434 | 2.968 | -4.580 | -1.483 | 3.6 | 1.362 | 450.3 |
| team_route | Region | Delayed CV | 180/180 | 11.0 | 2.257 | 4.000 | -4.278 | 0.380 | 0.0 | -0.000 | 318.6 |
| team_route | Region | Oracle | 180/180 | 0.0 | 0.000 | 4.000 | -1.086 | 1.500 | 0.0 | -0.000 | 195.0 |
| team_route | Region + area | Current CV | 180/180 | 11.6 | 2.384 | 4.000 | -2.709 | 1.500 | 0.0 | -0.000 | 334.9 |
| team_route | Region + area | Delayed CV | 180/180 | 8.8 | 1.295 | 4.000 | -2.856 | 1.500 | 0.0 | -0.000 | 314.7 |
| team_route | Region + area | Oracle | 180/180 | 0.0 | 0.000 | 4.000 | -1.230 | 1.500 | 0.0 | -0.000 | 228.5 |
| smooth_lane_change | Fixed reference | Current CV | 180/180 | 0.0 | 0.000 | 4.000 | -0.148 | 1.500 | 0.0 | -0.000 | 100.9 |
| smooth_lane_change | Fixed reference | Delayed CV | 180/180 | 0.0 | 0.000 | 4.000 | -0.140 | 1.500 | 0.0 | -0.000 | 97.9 |
| smooth_lane_change | Fixed reference | Oracle | 180/180 | 0.0 | 0.000 | 4.000 | -0.151 | 1.500 | 0.0 | -0.000 | 98.6 |
| smooth_lane_change | Region | Current CV | 180/180 | 0.0 | 0.000 | 4.000 | -0.296 | 1.500 | 0.0 | -0.000 | 196.3 |
| smooth_lane_change | Region | Delayed CV | 180/180 | 0.0 | 0.000 | 4.000 | -0.259 | 1.500 | 0.0 | -0.000 | 231.7 |
| smooth_lane_change | Region | Oracle | 180/180 | 0.0 | 0.000 | 4.000 | -0.374 | 1.500 | 0.0 | -0.000 | 210.2 |
| smooth_lane_change | Region + area | Current CV | 180/180 | 0.0 | 0.000 | 4.000 | -0.091 | 1.500 | 0.0 | -0.000 | 232.0 |
| smooth_lane_change | Region + area | Delayed CV | 180/180 | 0.0 | 0.000 | 4.000 | -0.100 | 1.500 | 0.0 | -0.000 | 233.2 |
| smooth_lane_change | Region + area | Oracle | 180/180 | 0.0 | 0.000 | 4.000 | -0.141 | 1.500 | 0.0 | -0.000 | 212.6 |

Margin violations use `< -1e-5 m`. The reserve is a world-altitude heuristic; outer-region distances remain car-center-frame measurements. Raw reserve margin, reserve slack, and outer-region slack are distinct quantities.

Source hashes intentionally differ in declared reserve implementation files. Matching configuration and communication histories and unchanged other numerical sources are checked. This does not substitute for code review or regression tests. For soft reserves, every accepted N-element slack list is finite, nonnegative within tolerance, matches the logged maximum and weight, and satisfies the stagewise relaxed prediction inequality.

Simulation waits for optimization. Shared-desktop solver timing is descriptive and does not establish real-time or compute-delay robustness.

Prior report prefixes remain intact. Outputs: `reserve-penalty-comparison.json/.csv/.md`, `reserve-penalty-runs.csv`, and `reserve-penalty-trajectories.png/.pdf`. The figure focuses on region/current-state-CV on the team route.
