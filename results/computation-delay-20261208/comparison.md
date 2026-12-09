# Prescribed computation-delay comparison

2/8 complete; all8 planned records retained.

All rows use the same 13-state smoothed predictor, hard-clipped plant, cost and constraints. One job in flight; zero-order hold until result arrival. Positive delays are total prescribed latency including any retry. State/plan delay compensation is not enabled.

| Information | Delay [ms] | Physical steps | Applied updates | Full box outside FOV | Full area RMS | Standoff RMS [m] | Soft outer max [m] | Actual tilt overrun [deg, 2 ms] | Max source age [s] |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| current_state_cv | 0 | 180/180 | 180 | 2.76% | 1.821 | 3.597 | 1.642 | 0.00000 | 0.00 |
| current_state_cv | 100 | 125/180 | 124 | 3.97% | 1.735 | 3.842 | 2.097 | 0.00000 | 0.10 |
| current_state_cv | 200 | 122/180 | 60 | 6.50% | 1.575 | 3.833 | 2.262 | 0.00000 | 0.30 |
| current_state_cv | 300 | 66/180 | 21 | 20.90% | 0.494 | 6.116 | 0.000 | 0.00000 | 0.50 |
| delayed_state_cv | 0 | 180/180 | 180 | 5.52% | 2.439 | 4.182 | 0.779 | 0.00000 | 0.70 |
| delayed_state_cv | 100 | 172/180 | 171 | 14.45% | 2.915 | 5.352 | 1.205 | 0.00000 | 0.80 |
| delayed_state_cv | 200 | 160/180 | 79 | 24.84% | 37.012 | 5.521 | 1.031 | 3.67313 | 0.90 |
| delayed_state_cv | 300 | 63/180 | 20 | 23.44% | 0.518 | 6.699 | 0.000 | 0.00000 | 1.00 |

Physical coverage and update count differ: held inputs continue moving the plant even without a fresh accepted decision. Every failure stops at its scheduled result-availability time. No failed input is applied. Initial hover intervals have no observation-age value.

Common-prefix comparison durations: current_state_cv: 6.6s, delayed_state_cv: 6.3s. Full-record metrics above must not be compared as if duration were equal. Detailed common-prefix quality and actual altitude/speed/center-depth margins are in `comparison.json`.

Both zero-delay full trajectories and all original arrays match the earlier audited matrix bitwise. Fresh 100ms-held-input and 2ms-sampled reintegration check all actual physics, including waiting intervals. The table is a latency-sensitivity experiment, not a real-time benchmark or hardware validation.
