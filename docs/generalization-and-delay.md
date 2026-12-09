# Prospective routes and prescribed computation delay

The starting controller is the audited bounded-smoothed 13-state configuration, `configs/framing_inner_loop_smooth_torque.json`. The prior [torque-regularization study](nlp-conditioning-and-saturation.md) completed 18/18 known development conditions. This follow-up fixes the controller, physical plant, costs and constraints, then tests new route/packet histories and computation latency separately. The old lag model remains regression/reference only.

## Why torque regularization helped, and what it did not solve

The accurate model contains body angular velocity, persistent yaw-reference memory and saturated inner-loop torques. Hard clipping changes slope abruptly at the torque limits. IPOPT's smooth local models can struggle when iterations repeatedly cross those switches. Exact saved-NLP diagnostics showed yaw/yaw-reference stationarity problems and proximity to torque-switching boundaries; fixed objective scaling alone solved none of five failures. Regularizing only the predictor's torque map made its derivatives continuous while retaining the physical state structure. The approximation has a pointwise torque error bound of 0.0005 N m, and independent input tests quantified the resulting small trajectory-error change against the unchanged hard-clipped plant.

The evidence supports that numerical intervention: four of five frozen NLPs and then all 18 closed-loop conditions pass. It does not prove clipping was the unique cause of every failure, nor guarantee global convergence. The frozen area/current probe still failed; its new closed-loop trajectory avoided that exact problem. Better local derivatives also do not correct stale commands, observation delay, imperfect physical parameters or unmodeled motors.

## First prospective route evaluation

The [protocol](../results/generalization-20261208/protocol.json) was written before any new-route optimization. It specifies 22 conditions: three objectives, three delayed-CV packet-loss seeds (11, 29, 47), and two new routes (18 conditions), plus region/current-CV and region/oracle anchors on both routes (four conditions). Each run requests 18 seconds. Both routes start at position zero with velocity (4, 0, 0) m/s and heading zero.

- `speed_weave`: x(t)=4t+3(1-cos(0.4t)), y(t)=2(1-cos(0.7t)), with analytic velocities and velocity-aligned heading. Forward speed ranges 2.8–5.2m/s; maximum absolute forward/lateral acceleration is 0.48/0.98m/s².
- `constant_radius_turn`: radius 18 m, speed 4 m/s, theta(t)=4t/18, x(t)=18sin(theta), y(t)=18(1-cos(theta)), and continuous heading theta. This tests sustained turning and heading progression.

All **22/22 complete**. All sampled whole-car FOV-loss and soft-outer violation metrics are zero. All 3,960 applied controls are freshly reintegrated; **161,710 audit checks pass**. A second replay samples 198,000 physical steps at 2 ms and finds no altitude, speed, roll/pitch or center-depth violations relative to the existing predicted-state bounds. The smallest observed margins are 2 m altitude, 8.642 m/s speed, 1.957 degrees attitude and 5.992 m center depth. Center-depth diagnostics linearly interpolate the original 100 ms vehicle positions between samples; regenerating the old Euler-integrated team route at 2 ms would change its path and is deliberately avoided.

Area regulation remains an objective tradeoff. The following ranges cover the three delayed-CV seeds, with equal 18 s duration:

| Route | Objective | Relative area-error RMS | Center-standoff RMS [m] |
|---|---|---:|---:|
| Speed weave | Fixed | 0.194–0.194 | 0.860–0.868 |
| Speed weave | Region | 1.545–1.608 | 3.261–3.295 |
| Speed weave | Region + area | 0.313–0.318 | 1.488–1.497 |
| Constant-radius turn | Fixed | 0.188–0.188 | 0.788–0.788 |
| Constant-radius turn | Region | 1.268–1.314 | 3.490–3.585 |
| Constant-radius turn | Region + area | 0.675–0.683 | 1.975–1.991 |

The area term improves size regulation relative to region-only on every tested new-route/seed pair; fixed reference still has the lowest area error. This is a geometric local-ellipse area estimate, not a detector or silhouette measurement. These new routes are smoother and less aggressive than the original team route. Three seeds and two routes provide limited prospective evidence, not a robustness guarantee. No results were used to retune this first evaluation; any future tuning makes these development cases.

[All 22 results](../results/generalization-20261208/comparison.md) · [Detailed audits and physical margins](../results/generalization-20261208/analysis.json)

## Prescribed delay with continued physics

The independent [delay protocol](../results/computation-delay-20261208/protocol.json) fixes eight team-route/region-controller conditions: current-CV and delayed-CV (the original seed 7), each with 0, 100, 200 or 300 ms of total computation latency. The same model, cost, bounds and plant are retained. Prescribed latency includes any existing cold retry; desktop wall time remains metadata and is not used to drive the experiment clock.

At each 100 ms boundary, any completed job first updates the command. If idle, the controller then starts a new solve from the current drone state and currently delivered vehicle information. While the result is pending, the physical MuJoCo plant continues at 2 ms under the old command. The initial held command is zero net acceleration and zero yaw rate. One job can be in flight; there is no queued parallel controller. For positive delay d control intervals, updates occur every max(1,d) intervals. No new job is started when its result would arrive after the 18 s window.

Communication is polled every 100 ms even while the controller is busy. Each saved decision records its feedback, message age, submit time, ready time and application time. Actual held inputs record the decision they came from and the increasing ages of both the drone observation and vehicle message. A rejected result stops the trajectory at its scheduled availability time after the old input has continued during that delay. Failed commands are never applied.

This first experiment deliberately does not compensate stale feedback or shift the returned plan to its application time. The existing optimizer warm-start policy also remains unchanged (one stage shift per solve). Thus 200/300 ms latency tests combine stale commands with the slower update cadence of a single computation resource. They do not isolate transport delay from update period or establish a universal delay margin. A follow-up compensation/update-period ablation is a separate intervention.

Only the two zero-delay conditions complete; all six positive-delay conditions stop after a rejected solve. Every planned condition is retained:

| Prescribed total latency | Current-CV physical duration | Delayed-CV physical duration |
|---|---:|---:|
| 0 ms | 18.0/18 s | 18.0/18 s |
| 100 ms | 12.5/18 s | 17.2/18 s |
| 200 ms | 12.2/18 s | 16.0/18 s |
| 300 ms | 6.6/18 s | 6.3/18 s |

Five final rejections report `Maximum_Iterations_Exceeded`; current-CV/200 ms reports `Infeasible_Problem_Detected`. These are local nonlinear-solver outcomes, not global infeasibility proofs. The delayed-information controller surviving longer at 100/200 ms does not establish that communication delay helps: it follows a different nonlinear closed-loop trajectory. Compare each information mode against its own zero-computation-delay reference.

The delayed-CV/200 ms case also violates realized state bounds before stopping. Its maximum absolute roll/pitch is **38.6731 degrees**, first crossing 35 degrees at 13.134 s (253 of 8,001 sampled states exceed the limit). Its minimum actual car-center optical depth is **−0.3035 m**, first crossing the 1 m predicted-depth boundary at 15.944 s (29 samples). These are actual-camera/attitude observations from the physical replay, distinct from accepted predicted constraints. All true thrust/torque hard limits remain satisfied, with no contacts. All eight records retain nonnegative actual altitude and speed margins over their observed duration; the other seven have no sampled attitude/depth violations. Partial records do not establish what would happen after their stopping times.

Full-record FOV losses have different time coverage. On equal-duration prefixes (6.6 s for current-CV and 6.3 s for delayed-CV), the 0/100/200 ms cases have zero whole-box FOV loss, while 300 ms produces 20.90% and 23.44%, respectively. Thus the 300 ms degradation is already visible before the other runs' later failures. The largest full-observed soft-outer excursion is 2.262 m; soft-region violations are reported independently from actual state bounds and actuator limits.

Both zero-delay records match **all 20 original saved arrays bitwise**, including full states, commands, predictions, camera geometry and internal feedback. The delay audit passes **40,983 checks**, freshly reintegrates all **1,068 actual control intervals**, and samples **53,400 physics steps**. Maximum replay discrepancy is 5.55e-17. The 253-test suite includes timing, initial hold, failed-result arrival, causal feedback, observation-age checks and adversarial corruptions. Data-integrity success verifies that the failures and violations were recorded consistently; it does not mean the delayed controller succeeds.

[All eight conditions and full observed metrics](../results/computation-delay-20261208/comparison.md) · [Latency/attitude comparison figure](../results/computation-delay-20261208/comparison.png) · [Timing and physics audit](../results/computation-delay-20261208/audit.json)

## Next controlled intervention

Keep this first delay matrix as the uncompensated reference. The next candidate should explicitly account for the old command that must remain active while a result is pending, and align the predicted drone/car states with the result's application time using only current feedback and delivered messages. Quantify that forward prediction error separately against the unchanged hard-clipped plant. A separate equal-update-period, zero-latency control can distinguish stale-command effects from the slower cadence at 200/300 ms. Do not combine this first compensation change with retuned weights, relaxed limits or new physical parameters. The numerical result supports delay-aware control as the next priority, while sourced actuator/inertial parameters and hardware identification remain necessary for actual sim-to-real validation.

## Reproduction

From `final_project`, choose new output directories:

```sh
.venv/bin/python -m pytest -q
.venv/bin/python scripts/run_generalization_study.py --prepare --output outputs/generalization
.venv/bin/python scripts/run_generalization_study.py --output outputs/generalization --route speed_weave
.venv/bin/python scripts/run_generalization_study.py --output outputs/generalization --route constant_radius_turn
.venv/bin/python scripts/summarize_generalization.py outputs/generalization
.venv/bin/python scripts/run_delay_study.py --prepare --output outputs/delay
.venv/bin/python scripts/run_delay_study.py --output outputs/delay --mode current_state_cv
.venv/bin/python scripts/run_delay_study.py --output outputs/delay --mode delayed_state_cv
.venv/bin/python tools/audit_delay_study.py outputs/delay
.venv/bin/python scripts/summarize_delay_study.py outputs/delay
```

Runner exit 2 means the requested records include partial failures; it does not mean the remaining conditions were omitted. Audits can pass for faithfully recorded failures. The two zero-delay full-array regressions use the original audited team-route matrix as a fixed reference. Physics is still illustrative: no sourced/identified parameter replacement, rotor mixing, motor response, wind or hardware experiment is introduced here.
