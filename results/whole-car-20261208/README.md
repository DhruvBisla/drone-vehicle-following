# Whole-car visibility ablation

Same attitude-aware model, cost, weights, plant, camera, initial state, route and information. Only FOV/depth constrained geometry changes from a ground-reference point to eight car-box corners. All rates include initialization; 180 steps correspond to 181 state samples. Failed runs remain in the table; partial scores are not full-duration comparisons.

| Route | Information | Constraint | Steps | Box outside | Point outside | Standoff RMSE [m] | Min distance [m] | Distance violation | Solve p95 [ms] |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|
| team_route | current_state_cv | point | 180/180 | 50.8% | 0.0% | 1.426 | 4.135 | 0.0% | 40.5 |
| team_route | delayed_state_cv | point | 180/180 | 60.2% | 3.9% | 1.951 | 3.789 | 7.7% | 68.1 |
| team_route | shared_ctrv | point | 180/180 | 65.2% | 1.1% | 2.200 | 3.798 | 5.0% | 51.7 |
| team_route | perfect_lookahead | point | 180/180 | 19.3% | 0.0% | 0.545 | 7.507 | 0.0% | 36.3 |
| team_route | current_state_cv | 8 corners | 180/180 | 16.6% | 0.0% | 5.214 | 4.913 | 0.0% | 310.4 |
| team_route | delayed_state_cv | 8 corners | 180/180 | 22.1% | 0.0% | 7.063 | 4.949 | 0.0% | 265.1 |
| team_route | shared_ctrv | 8 corners | 180/180 | 13.3% | 0.0% | 4.966 | 5.095 | 0.0% | 284.9 |
| team_route | perfect_lookahead | 8 corners | 180/180 | 0.0% | 0.0% | 2.170 | 7.516 | 0.0% | 153.7 |
| smooth_lane_change | current_state_cv | point | 180/180 | 2.2% | 0.0% | 0.487 | 7.942 | 0.0% | 36.0 |
| smooth_lane_change | delayed_state_cv | point | 180/180 | 2.2% | 0.0% | 0.498 | 7.924 | 0.0% | 39.0 |
| smooth_lane_change | shared_ctrv | point | 180/180 | 2.2% | 0.0% | 0.492 | 7.923 | 0.0% | 33.0 |
| smooth_lane_change | perfect_lookahead | point | 180/180 | 2.8% | 0.0% | 0.471 | 7.928 | 0.0% | 35.1 |
| smooth_lane_change | current_state_cv | 8 corners | 180/180 | 0.0% | 0.0% | 0.530 | 7.938 | 0.0% | 121.9 |
| smooth_lane_change | delayed_state_cv | 8 corners | 180/180 | 0.0% | 0.0% | 0.539 | 7.922 | 0.0% | 147.9 |
| smooth_lane_change | shared_ctrv | 8 corners | 180/180 | 0.0% | 0.0% | 0.538 | 7.920 | 0.0% | 130.0 |
| smooth_lane_change | perfect_lookahead | 8 corners | 180/180 | 0.0% | 0.0% | 0.519 | 7.927 | 0.0% | 134.1 |

Full numeric details, shared slack maxima, unclipped projected bounding-rectangle area, minimum physical FOV margin and deadline misses are in `comparison.csv`. Area is a geometric bounding rectangle, not an ellipsoid silhouette, image measurement or detection confidence.

The two route processes overlapped on a shared desktop. Timing includes solve/validation only; it is not an isolated benchmark. Constraints are soft and model-based: no robust visibility, separation, collision-avoidance or real-time guarantee is implied.
