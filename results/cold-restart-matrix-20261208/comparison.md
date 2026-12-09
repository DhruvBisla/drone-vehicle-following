# Full-matrix single-cold-restart comparison

Complete: baseline 12/18; cold restart 13/18.

8 retries: 3 accepted, 5 rejected. Counts include primary failures even when the final action is accepted. All original costs and bounds remain fixed.

| Route | Objective | Information | Before steps | After steps | Accepted / attempted retries |
|---|---|---|---:|---:|---:|
| team_route | framing_fixed | current_state_cv | 129/180 | 129/180 | 0/1 |
| team_route | framing_fixed | delayed_state_cv | 114/180 | 117/180 | 1/2 |
| team_route | framing_fixed | perfect_lookahead | 180/180 | 180/180 | 0/0 |
| team_route | framing_region | current_state_cv | 118/180 | 180/180 | 2/2 |
| team_route | framing_region | delayed_state_cv | 116/180 | 116/180 | 0/1 |
| team_route | framing_region | perfect_lookahead | 180/180 | 180/180 | 0/0 |
| team_route | framing_region_area | current_state_cv | 117/180 | 117/180 | 0/1 |
| team_route | framing_region_area | delayed_state_cv | 116/180 | 116/180 | 0/1 |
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

Per-pair common-duration geometry metrics and each policy's full-coverage metrics are in `comparison.json`. Soft-outer violations remain distinct from completion. Solver time includes both attempts and physics waits for optimization. The original default has recovery disabled.

Protocol checks require all 18 conditions on both sides, identical configuration except the recovery flag and description, unchanged physical/predictor/communication source hashes, identical communication arrays and current-state feedback alignment. Source snapshots retain implementation differences.
