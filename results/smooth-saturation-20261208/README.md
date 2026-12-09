# Bounded predictor torque regularization

**18/18 complete**, versus **13/18** for the same accurate 13-state predictor with hard torque clipping. All five previously stopped team-route conditions recover. The actual MuJoCo plant retains hard torque clipping. Costs, physical parameters, constraints, solver settings and the existing single-cold-retry policy remain fixed. The candidate is `configs/framing_inner_loop_smooth_torque.json`.

The predictor alone approximates each torque clip with epsilon = 0.001 N m and pointwise error at most 0.0005 N m. [Exact diagnostic rationale and limitations](../../docs/nlp-conditioning-and-saturation.md) include the rejected fixed-objective-scaling trial, raw residuals/stationarity, unchanged warm starts, and independent prediction-error measurements. The old lag model is regression/reference only.

- `frozen-*`: five exact-state/parameter/initialization probes; four accepted, area/current still rejected. No diagnostic commands executed.
- `independent-validation-final`: six exogenous 10-second cases, 600 actual hard-plant steps and 600 fresh reintegrated steps; all fixed error-increase criteria pass. The additional saturation case is development stress evidence, not blind held-out validation. `independent-validation` preserves the earlier five-case preliminary result.
- `team_route`, `smooth_lane_change`: full matrices with exact configs, package/source hashes, communication histories, accepted predictions and solver diagnostics. Each route has nine complete runs. Both runner commands exit 0.
- [comparison.md](comparison.md), [comparison.json](comparison.json), [comparison.png](comparison.png): all 18 matched pairs, completion and common-prefix quality separated. One retry at region/delayed step 125 succeeds; 3,241 NLP attempts produce 3,240 applied commands and one rejected primary attempt.
- [audit.json](audit.json): 125,296 checks, zero errors, all 3,240 applied controls reintegrated through fresh hard-clipped MuJoCo plants. Maximum discrepancy 1.39e-17. Same-model checks cover 64,800 predicted transitions and are not independent physical validation.
- `tests-final.log`: 240 tests pass, including unchanged zero-smoothing behavior and detection of an incorrect audit smoothing coefficient.
- `source_snapshot`, `source-manifest.json`: frozen numerical/config/validation source; `predictor-change.diff` shows the only numerical changes versus the hard-predictor baseline. `analysis_snapshot` and `analysis-manifest.json` preserve final analysis/audit/test scripts.

Completion does not remove the framing/region tradeoff: six causal team-route runs have 2.76–6.63% whole-box FOV loss, maximum soft-outer violation across the matrix is 2.611 m, and one actual sample reaches 35.0061 degrees versus the 35-degree predicted-state bound. Minimum altitude is 3.774 m; maximum sampled speed is 12.441 m/s. These observations are retained separately from accepted predicted constraints and true actuator limits.

Median per-condition solve times are 108–404 ms, with a 4.32 s maximum; physics waits for optimization. This is offline development evidence on two known routes and one loss seed. Hardware sim-to-real accuracy, recursive feasibility and real-time 10 Hz operation remain unverified. See the report for reproduction commands and the next controlled experiments.
