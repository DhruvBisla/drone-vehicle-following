# Accurate inner-loop prediction: NLP diagnosis and torque regularization

The 13-state rigid-body/inner-loop predictor remains the research mainline. The old nine-state lag model is a regression/reference model, even though its earlier completion count was higher. Numerical difficulty should be addressed without discarding body angular velocity, persistent yaw-reference memory or the actual plant's actuator limits. This study keeps the illustrative MuJoCo plant fixed; it does not establish hardware sim-to-real accuracy.

## Exact failure reproduction

The hard-torque predictor with adaptive IPOPT and one cold retry completed 13 of 18 conditions. The five remaining stops are all on the team route. An observation-only wrapper captured each rejected primal, the exact warm start, parameters, bounds, multipliers, full IPOPT iteration history and serialized objective/constraints. All five closed-loop reruns reproduce every saved array bitwise. Replaying each final rejected NLP directly with its original automatic scaling reproduces its final primal exactly (maximum difference zero). Eleven rejected attempts are retained, including intermediate failures later recovered by the cold retry.

The table below describes the **final cold attempt**, not an executed command. Primal residual is maximum raw bound violation; stationarity is the infinity norm of the unscaled Lagrangian gradient. IPOPT's scaled dual residual is a different quantity.

| Objective / information | Applied steps before stop | Raw primal residual | Raw stationarity |
|---|---:|---:|---:|
| Fixed / current CV | 129 | 6.00e-8 | 0.445 |
| Fixed / delayed CV | 117 | 7.08e-4 | 1.67 |
| Region / delayed CV | 116 | 0.144 | 96.5 |
| Region + area / current CV | 117 | 0.0438 | 26.9 |
| Region + area / delayed CV | 116 | 1.65e-6 | 6.58 |

Thus some rejected iterates already satisfy the original constraints to tolerance, while others do not. An iteration-limit status is not a proof of infeasibility. The active constraint Jacobians have full row rank at the recorded threshold; their nonzero singular-value condition ratios range from about 121 to 4,534. This is a local Jacobian diagnostic, not a condition estimate for the full KKT system or proof of good conditioning. Largest stationarity components frequently involve yaw and yaw-reference states. Predicted yaw torque clips during 11.5–30% of the inspected RK4 evaluations, with some evaluations close to the switching boundary.

Warm-start and scale effects were inspected separately. Cold initial objective gradients can be extremely large, and automatic objective scaling can make reported dual residuals appear small while raw stationarity remains material. Fixing a positive objective scale of 0.1 and disabling gradient-based scaling changes neither the mathematical minimizer nor relative cost weights, but solves **0 of these 5** frozen problems within the same 250 iterations. That isolated candidate is rejected and is not combined with the following approximation.

The exact captures, Jacobian diagnostics, clipping measurements and failed scale experiment are preserved in [the diagnosis archive](../results/nlp-conditioning-20261208/README.md).

## One bounded predictor approximation

Only the predictor's per-axis torque clipping is regularized. For requested torque q, magnitude limit L and epsilon = 0.001 N m,

```text
smooth_clip(q) = 0.5 * (sqrt((q + L)^2 + epsilon^2)
                     - sqrt((q - L)^2 + epsilon^2))
```

This function stays within [-L, L]. Its pointwise difference from hard clipping is at most epsilon/2 = 0.0005 N m. This algebraic bound does not bound accumulated trajectory error. The true MuJoCo plant continues to use hard clipping. Predictor thrust clipping, physical mass/inertia/gains, constraints, costs, horizon, substeps, IPOPT settings and the existing single-cold-retry policy are unchanged. The zero-smoothing default executes the original predictor graph, with a bitwise regression check.

Each frozen probe uses the exact saved parameter vector and primal initialization. It also verifies the original objective and constraint bounds are unchanged. Four of five probes pass the existing solution gate: region/delayed in 72 iterations, fixed/current and fixed/delayed in 41, and area/delayed in 63. Area/current still reaches the 250-iteration limit and is rejected. No diagnostic command is executed. Evaluating accepted smoothed solutions against the original hard-predictor dynamics gives maximum residuals of 5.35e-5–1.29e-4; these are approximation residuals, not observed physical constraint violations.

## Independent error check against the hard plant

The coefficient is fixed before validation. Five existing exogenous 10-second command sequences are supplemented by a sixth sequence with frequent yaw-rate reversals and coupled translation. The sixth is an added stress test, not a blind held-out trial. Initial altitude is 100 m to avoid ground contact. All 600 actual plant steps are freshly reintegrated and reproduce the saved state/quaternion arrays exactly. Two-second predictions initialize once and then propagate known inputs without future state resets.

All six cases pass the prespecified absolute error-increase criteria: 0.005 m in terminal position RMS, 0.1 degrees in terminal attitude RMS, and 0.005 m/s in one-step velocity RMS. Across the six cases, the largest positive position RMS increase is 1.12e-7 m. The saturation-focused case clips yaw torque in 4,346 of 5,000 physics steps (86.92%); terminal attitude RMS increases by 0.00341 degrees while position RMS decreases by 1.71e-6 m. These findings support a small local approximation on these inputs, not a uniform trajectory-error guarantee.

[Protocol and detailed errors](../results/smooth-saturation-20261208/independent-validation-final/protocol.json) · [Validation results](../results/smooth-saturation-20261208/independent-validation-final/summary.json)

## Matched closed-loop comparison

The comparison uses the previous 13/18 hard-predictor matrix, with identical routes, initial states, communication histories, objectives and constraints. All 18 combinations are run, including conditions that previously completed. Common-duration quality is reported separately from full-run completion and soft-outer violations. Frozen-NLP success alone does not establish closed-loop recovery.

The smoothed predictor completes **18/18**, compared with **13/18** for the accurate hard-predictor baseline. All five previously stopped conditions now execute 180 commands. The other thirteen conditions remain complete. Only region/delayed requires a cold retry, at step 125; it passes the unchanged solution gate. Across the matrix, 3,241 NLP attempts produce 3,240 applied commands and one rejected primary attempt. No rejected input is applied. The area/current frozen probe's failure is retained: the complete smoothed closed loop follows a different trajectory and never reaches that exact saved problem.

| Previously stopped team-route condition | Before | After | Full-run box outside FOV | Full-run maximum outer violation |
|---|---:|---:|---:|---:|
| Fixed / current CV | 129/180 | 180/180 | 6.08% | 0 m |
| Fixed / delayed CV | 117/180 | 180/180 | 6.08% | 0.254 m |
| Region / delayed CV | 116/180 | 180/180 | 5.52% | 0.779 m |
| Region + area / current CV | 117/180 | 180/180 | 6.63% | 0.890 m |
| Region + area / delayed CV | 116/180 | 180/180 | 4.42% | 2.611 m |

Completion does not establish satisfactory framing or hard outer-region feasibility. The outer box remains the previously chosen soft constraint. Region/current changes from 3.87% to 2.76% whole-box FOV loss but its full-run maximum outer violation rises from 1.553 to 1.642 m. All nine smooth-route and all three team-route oracle runs retain zero sampled whole-box FOV loss. Pairwise quality comparisons use the common duration; the table above instead labels full-run observations explicitly.

Across all new records, minimum altitude is 3.774 m and maximum sampled speed is 12.441 m/s. **One actual plant sample reaches 35.0061 degrees of roll/pitch magnitude per axis**, about 0.0061 degrees above the 35-degree predicted-state bound. All accepted predicted constraints still pass. This small observed mismatch is retained rather than rounded into a claim of exact realized state-bound compliance. Hard actuator clipping remains enforced by the plant; a predicted state constraint is not a continuous-time physical safety guarantee.

Verification: **240 tests pass**; **125,296 audit checks pass with zero errors**, including fresh hard-plant reintegration of all **3,240 commands**. Maximum reintegration discrepancy is 1.39e-17. All 64,800 saved predicted transitions match the configured smoothed predictor within 4.69e-9; maximum accepted NLP constraint residual is 6.00e-8. The same-model recurrence checks saved equalities, whereas the separate 600-step exogenous study measures predictor-to-plant error. Numerical source hashes match the frozen sources; only the predictor and its controller argument plumbing differ from the baseline.

Per-condition median solve times are approximately 108–404 ms; the longest solve takes 4.32 s. Shared desktop load and graph initialization affect these measurements. Physics waits for optimization, so **10 Hz real-time closed-loop operation is not established**. Two previously inspected routes and one communication seed do not establish robustness beyond this matrix.

[All 18 matched results](../results/smooth-saturation-20261208/comparison.md) · [Coverage and common-prefix figure](../results/smooth-saturation-20261208/comparison.png) · [Audit](../results/smooth-saturation-20261208/audit.json)

The bounded smoothed 13-state configuration is the next research starting point, with the hard-predictor variant retained for ablation and the lag model retained for regression/reference. Next work should check whether this result persists under new routes, seeds and explicit computation delay, characterize constraint margins against actual plant prediction error, and introduce sourced or identified actuator/mass/inertia parameters as separate controlled variants. No physical parameter change is justified by the present numerical result alone.

## Reproduction

From `final_project`, use fresh output directories:

```sh
.venv/bin/python -m pytest -q
.venv/bin/python scripts/validate_torque_smoothing.py --output outputs/smooth-validation
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_inner_loop_smooth_torque.json --scenario team_route --output outputs/smooth/team_route
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_inner_loop_smooth_torque.json --scenario smooth_lane_change --output outputs/smooth/smooth_lane_change
.venv/bin/python scripts/summarize_torque_smoothing.py outputs/smooth
.venv/bin/python tools/audit_framing_results.py outputs/smooth/team_route outputs/smooth/smooth_lane_change --output outputs/smooth/audit.json
```

Remaining physical limitations include illustrative inertia/gains, ideal full-state feedback, ideal collective thrust/body torques, and absence of rotor mixing, motor response, wind and aerodynamic drag. Closing predictor-to-MuJoCo mismatch is useful groundwork; closing sim-to-real requires sourced parameters, identification and ultimately hardware data.
