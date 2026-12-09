# Hard versus soft outer-region feasibility

Completed requested runs: hard 13/18; soft 17/18.

The only configured change within each pair is the outer-region policy. The soft candidate adds six nonnegative face slacks in meters, with a 1 m normalization and per-stage penalty `weight * (sum(slack) + sum(slack^2))`, where weight = 1000. Bounds, camera, target geometry, MPC horizon, physical limits, preferred-region/area objectives, initial condition and communication realization match. The original hard formulation remains available.

Pairwise FOV, preferred-region and area comparisons below use the same prefix duration, including initialization. Completion is reported separately. A partial hard trajectory is never counted as a full-duration success. The oracle is perfect lookahead, not a communication implementation.

| Route | Objective | Information | Hard steps | Soft steps | Common duration [s] | Box outside H / S [%] | Region RMS H / S [m] | Area error RMS H / S |
|---|---|---|---:|---:|---:|---:|---:|---:|
| team_route | Fixed reference | Current CV | 180/180 | 180/180 | 18 | 7.7 / 7.7 | 0.671 / 0.671 | 1.330 / 1.330 |
| team_route | Fixed reference | Delayed CV | 120/180 | 180/180 | 12 | 5.0 / 5.0 | 1.227 / 1.227 | 0.996 / 0.982 |
| team_route | Fixed reference | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.291 / 0.291 | 0.200 / 0.200 |
| team_route | Region | Current CV | 110/180 | 164/180 | 11 | 0.0 / 0.0 | 0.686 / 0.686 | 0.523 / 0.523 |
| team_route | Region | Delayed CV | 123/180 | 180/180 | 12.3 | 5.6 / 5.6 | 0.770 / 0.769 | 1.657 / 1.637 |
| team_route | Region | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.307 / 0.307 | 0.318 / 0.318 |
| team_route | Region + area | Current CV | 111/180 | 180/180 | 11.1 | 0.0 / 0.0 | 0.646 / 0.643 | 0.548 / 0.511 |
| team_route | Region + area | Delayed CV | 120/180 | 180/180 | 12 | 0.8 / 0.8 | 0.789 / 0.789 | 0.600 / 0.602 |
| team_route | Region + area | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.307 / 0.307 | 0.275 / 0.275 |
| smooth_lane_change | Fixed reference | Current CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.295 / 0.295 | 0.175 / 0.175 |
| smooth_lane_change | Fixed reference | Delayed CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.294 / 0.294 | 0.176 / 0.176 |
| smooth_lane_change | Fixed reference | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.293 / 0.293 | 0.171 / 0.171 |
| smooth_lane_change | Region | Current CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.313 / 0.313 | 0.595 / 0.595 |
| smooth_lane_change | Region | Delayed CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.313 / 0.313 | 0.484 / 0.484 |
| smooth_lane_change | Region | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.312 / 0.312 | 0.808 / 0.808 |
| smooth_lane_change | Region + area | Current CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.314 / 0.314 | 0.237 / 0.237 |
| smooth_lane_change | Region + area | Delayed CV | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.313 / 0.313 | 0.234 / 0.234 |
| smooth_lane_change | Region + area | Oracle | 180/180 | 180/180 | 18 | 0.0 / 0.0 | 0.312 / 0.312 | 0.227 / 0.227 |

## Soft trajectories over their full observed duration

These are observed-trajectory metrics, not hard/soft quality differences. A stopped soft run, if any, is explicitly marked by its step count. Outer distance is Euclidean distance to the original box; per-face maxima and predicted face slacks are separate fields in `runs.csv` and `comparison.json`. Outside fractions use a `1e-5 m` threshold. The center-depth minimum uses actual attitude; separation still uses the ground-reference point.

| Route | Objective | Information | Steps | Box outside [%] | Outer outside [%] | Max outer distance [m] | Min ground distance [m] | Min center distance [m] | Min altitude [m] | Max speed [m/s] | Min center depth [m] | Solve p95 [ms] |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| team_route | Fixed reference | Current CV | 180/180 | 7.7 | 0.0 | 0.000 | 7.034 | 6.644 | 3.767 | 12.313 | 6.058 | 281.6 |
| team_route | Fixed reference | Delayed CV | 180/180 | 31.5 | 6.6 | 0.349 | 6.325 | 5.888 | 3.401 | 12.606 | 5.110 | 564.0 |
| team_route | Fixed reference | Oracle | 180/180 | 0.0 | 0.0 | 0.000 | 9.962 | 9.686 | 4.000 | 10.948 | 9.588 | 172.8 |
| team_route | Region | Current CV | 164/180 | 27.9 | 12.7 | 2.428 | 5.735 | 5.118 | 2.896 | 11.662 | 2.703 | 487.6 |
| team_route | Region | Delayed CV | 180/180 | 11.6 | 9.4 | 2.896 | 6.848 | 6.365 | 4.000 | 11.230 | 3.227 | 495.3 |
| team_route | Region | Oracle | 180/180 | 0.0 | 0.0 | 0.000 | 9.962 | 9.686 | 4.000 | 10.454 | 9.588 | 270.1 |
| team_route | Region + area | Current CV | 180/180 | 4.4 | 6.6 | 0.979 | 7.894 | 7.412 | 4.000 | 10.966 | 6.896 | 344.1 |
| team_route | Region + area | Delayed CV | 180/180 | 8.8 | 6.6 | 1.295 | 7.035 | 6.578 | 4.000 | 11.355 | 3.776 | 363.8 |
| team_route | Region + area | Oracle | 180/180 | 0.0 | 0.0 | 0.000 | 9.962 | 9.686 | 4.000 | 10.671 | 9.588 | 258.1 |
| smooth_lane_change | Fixed reference | Current CV | 180/180 | 0.0 | 0.0 | 0.000 | 9.962 | 9.686 | 4.000 | 5.537 | 9.588 | 111.5 |
| smooth_lane_change | Fixed reference | Delayed CV | 180/180 | 0.0 | 0.0 | 0.000 | 9.962 | 9.686 | 4.000 | 5.575 | 9.588 | 117.2 |
| smooth_lane_change | Fixed reference | Oracle | 180/180 | 0.0 | 0.0 | 0.000 | 9.962 | 9.686 | 4.000 | 5.743 | 9.588 | 116.5 |
| smooth_lane_change | Region | Current CV | 180/180 | 0.0 | 0.0 | 0.000 | 9.962 | 9.686 | 4.000 | 5.523 | 9.588 | 248.0 |
| smooth_lane_change | Region | Delayed CV | 180/180 | 0.0 | 0.0 | 0.000 | 9.962 | 9.686 | 4.000 | 5.418 | 9.588 | 254.0 |
| smooth_lane_change | Region | Oracle | 180/180 | 0.0 | 0.0 | 0.000 | 9.815 | 9.398 | 4.000 | 5.979 | 9.371 | 271.0 |
| smooth_lane_change | Region + area | Current CV | 180/180 | 0.0 | 0.0 | 0.000 | 9.962 | 9.686 | 4.000 | 5.574 | 9.588 | 295.9 |
| smooth_lane_change | Region + area | Delayed CV | 180/180 | 0.0 | 0.0 | 0.000 | 9.962 | 9.686 | 4.000 | 5.568 | 9.588 | 284.2 |
| smooth_lane_change | Region + area | Oracle | 180/180 | 0.0 | 0.0 | 0.000 | 9.962 | 9.686 | 4.000 | 5.701 | 9.588 | 236.7 |

The outer box is an operating preference in the soft candidate, not an invariant or certified safe set. Physical prediction limits remain hard, while FOV/depth-to-corners and ground-point separation retain the previously defined soft penalties. Successful optimization and completion do not establish recursive feasibility or physical safety.

Timing is descriptive on a shared desktop. Simulation waits for optimization; these runs do not model compute-delay effects or establish real-time performance.

Files: `comparison.csv` contains the common-prefix pairs; `runs.csv` contains all full observed-run metrics; `comparison.json` combines both and records checked summary hashes. `failure-trajectories.png/.pdf` shows the originally failed conditions. Run `python scripts/summarize_outer_feasibility.py <directory>` from the project environment to regenerate this report.
