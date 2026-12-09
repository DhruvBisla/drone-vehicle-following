# Matched following-region and image-area study

All variants share the camera, target center, reference pose, outer region, whole-box visibility, attitude model, plant, input limits, initial state, velocity/image-motion regularizers and weights. The region variant replaces only the fixed position penalty; the area variant additionally adds weight 1 on relative local ellipsoid-area error. Area is evaluated with physical depth, separately from the guarded optimizer surrogate.

Every row includes initialization. Partial runs are retained; compare common-duration metrics in `common-prefix.json` if completion differs. Standoff is measured to the car center; separation remains measured to the ground-reference point. Fixed-offset error alone is not the region task objective.

| Group | Information | Objective | Steps | Box outside | Region distance RMS [m] | Relative area error RMS | Outer region outside | Center standoff RMSE [m] |
|---|---|---|---:|---:|---:|---:|---:|---:|
| straight_nominal | current_state_cv | Fixed reference | 20/20 | 0.0% | 0.000 | 0.000 | 0.0% | 0.000 |
| straight_nominal | current_state_cv | Region | 20/20 | 0.0% | 0.000 | 0.000 | 0.0% | 0.000 |
| straight_nominal | current_state_cv | Region + area | 20/20 | 0.0% | 0.000 | 0.000 | 0.0% | 0.000 |
| straight_recovery | current_state_cv | Fixed reference | 40/40 | 0.0% | 0.618 | 0.379 | 0.0% | 1.649 |
| straight_recovery | current_state_cv | Region | 40/40 | 0.0% | 0.657 | 0.710 | 0.0% | 2.776 |
| straight_recovery | current_state_cv | Region + area | 40/40 | 0.0% | 0.658 | 0.500 | 0.0% | 2.138 |
| team_route | current_state_cv | Fixed reference | 180/180 | 7.7% | 0.671 | 1.330 | 0.0% | 3.132 |
| team_route | delayed_state_cv | Fixed reference | 120/180 | 5.0% | 1.227 | 0.996 | 0.8% | 3.464 |
| team_route | perfect_lookahead | Fixed reference | 180/180 | 0.0% | 0.291 | 0.200 | 0.0% | 0.829 |
| team_route | current_state_cv | Region | 110/180 | 0.0% | 0.686 | 0.523 | 0.0% | 3.292 |
| team_route | delayed_state_cv | Region | 123/180 | 5.6% | 0.770 | 1.657 | 0.0% | 3.985 |
| team_route | perfect_lookahead | Region | 180/180 | 0.0% | 0.307 | 0.318 | 0.0% | 1.829 |
| team_route | current_state_cv | Region + area | 111/180 | 0.0% | 0.646 | 0.548 | 0.0% | 3.399 |
| team_route | delayed_state_cv | Region + area | 120/180 | 0.8% | 0.789 | 0.600 | 0.0% | 3.956 |
| team_route | perfect_lookahead | Region + area | 180/180 | 0.0% | 0.307 | 0.275 | 0.0% | 1.821 |
| smooth_lane_change | current_state_cv | Fixed reference | 180/180 | 0.0% | 0.295 | 0.175 | 0.0% | 0.778 |
| smooth_lane_change | delayed_state_cv | Fixed reference | 180/180 | 0.0% | 0.294 | 0.176 | 0.0% | 0.782 |
| smooth_lane_change | perfect_lookahead | Fixed reference | 180/180 | 0.0% | 0.293 | 0.171 | 0.0% | 0.777 |
| smooth_lane_change | current_state_cv | Region | 180/180 | 0.0% | 0.313 | 0.595 | 0.0% | 2.392 |
| smooth_lane_change | delayed_state_cv | Region | 180/180 | 0.0% | 0.313 | 0.484 | 0.0% | 2.065 |
| smooth_lane_change | perfect_lookahead | Region | 180/180 | 0.0% | 0.312 | 0.808 | 0.0% | 2.921 |
| smooth_lane_change | current_state_cv | Region + area | 180/180 | 0.0% | 0.314 | 0.237 | 0.0% | 1.217 |
| smooth_lane_change | delayed_state_cv | Region + area | 180/180 | 0.0% | 0.313 | 0.234 | 0.0% | 1.244 |
| smooth_lane_change | perfect_lookahead | Region + area | 180/180 | 0.0% | 0.312 | 0.227 | 0.0% | 1.013 |

The two maneuver-route processes and short checks overlapped on a shared desktop. Timing is descriptive solve/validation time, not a real-time benchmark. Simulated physics waits for optimization; no compute-delay robustness or physical safety guarantee is established.

Configuration: `configs/framing_objectives.json`; nominal consistency check: `configs/framing_nominal_check.json`. Geometry/model assumptions and reproduction commands are documented in `docs/framing-objectives.md`.
