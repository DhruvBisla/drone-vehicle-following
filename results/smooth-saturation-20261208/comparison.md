# Full-matrix torque-smoothing comparison

Complete: baseline 13/18; smoothed predictor 18/18.

1 retries: 1 accepted, 0 rejected. Counts include primary failures even when the final action is accepted. All original costs and bounds remain fixed.

| Route | Objective | Information | Before steps | After steps | Accepted / attempted retries |
|---|---|---|---:|---:|---:|
| team_route | framing_fixed | current_state_cv | 129/180 | 180/180 | 0/0 |
| team_route | framing_fixed | delayed_state_cv | 117/180 | 180/180 | 0/0 |
| team_route | framing_fixed | perfect_lookahead | 180/180 | 180/180 | 0/0 |
| team_route | framing_region | current_state_cv | 180/180 | 180/180 | 0/0 |
| team_route | framing_region | delayed_state_cv | 116/180 | 180/180 | 1/1 |
| team_route | framing_region | perfect_lookahead | 180/180 | 180/180 | 0/0 |
| team_route | framing_region_area | current_state_cv | 117/180 | 180/180 | 0/0 |
| team_route | framing_region_area | delayed_state_cv | 116/180 | 180/180 | 0/0 |
| team_route | framing_region_area | perfect_lookahead | 180/180 | 180/180 | 0/0 |
| smooth_lane_change | framing_fixed | current_state_cv | 180/180 | 180/180 | 0/0 |
| smooth_lane_change | framing_fixed | delayed_state_cv | 180/180 | 180/180 | 0/0 |
| smooth_lane_change | framing_fixed | perfect_lookahead | 180/180 | 180/180 | 0/0 |
| smooth_lane_change | framing_region | current_state_cv | 180/180 | 180/180 | 0/0 |
| smooth_lane_change | framing_region | delayed_state_cv | 180/180 | 180/180 | 0/0 |
| smooth_lane_change | framing_region | perfect_lookahead | 180/180 | 180/180 | 0/0 |
| smooth_lane_change | framing_region_area | current_state_cv | 180/180 | 180/180 | 0/0 |
| smooth_lane_change | framing_region_area | delayed_state_cv | 180/180 | 180/180 | 0/0 |
| smooth_lane_change | framing_region_area | perfect_lookahead | 180/180 | 180/180 | 0/0 |

Per-pair common-duration geometry metrics and each policy's full-coverage metrics are in `comparison.json`. Soft-outer violations remain distinct from completion. Solver time includes both attempts and physics waits for optimization. Both configurations retain the same single-cold-retry policy. The accurately modeled inner loop remains the research mainline; the lag model is regression/reference only.

Protocol checks require all 18 conditions on both sides, identical configuration except predictor smoothing and description, unchanged physical/communication source hashes, identical communication arrays and current-state feedback alignment. Source snapshots retain implementation differences.
