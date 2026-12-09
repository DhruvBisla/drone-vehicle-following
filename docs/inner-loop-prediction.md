# Inner-loop-aware prediction

**Current research direction (December 8):** retain the accurate 13-state predictor and work on its numerical convergence. The old lag model is a regression/reference model; its higher historical completion rate is not a reason to discard the more faithful dynamics. See [the exact NLP diagnosis and bounded torque-regularization study](nlp-conditioning-and-saturation.md). Historical experiments and negative results below are preserved.

The [outer-region study](outer-region-feasibility.md) recovered four of five stopped conditions by softening the following box, but region/current CV still stopped at 16.4 s. Two added braking reserves did not resolve it. Later accepted one-step predictions differed from the plant by roughly 31° in yaw, 26° in roll and up to 0.44 m/s in vertical speed. This study changes prediction dynamics and the current internal-state feedback used by that prediction, while preserving the simulated plant and framing objectives.

## Missing internal state

The old nine-state predictor applies the commanded yaw rate immediately and represents roll/pitch with a first-order lag. In `MuJoCoPlant`, a geometric PD loop generates bounded torques, actual body angular velocity persists, and a separate yaw reference integrates commands across control steps. That reference is not reset to the actual yaw each time the optimizer runs. Body yaw rate and Euler yaw rate also differ when the body tilts.

[Saved yaw-memory diagnostics](../results/inner-loop-20261208/yaw-memory-diagnosis.json) find a maximum reference/actual-yaw gap of about 1.71 rad along the longer region/current records. In the final 3 s of the soft-outer record, yaw torque saturation covers about 77% of physics substeps. These are observations motivating an explicit state model, not a causal decomposition of the old failure.

The new state is

$$
x=[p_W^\top,v_W^\top,\psi,\phi,\theta,\omega_B^\top,\psi_{\rm ref}]^\top\in\mathbb R^{13}.
$$

Its first nine entries retain the old layout. The extra states are body angular velocity and integrated yaw reference. At each MPC update they are initialized from the **current** simulated plant and inner-controller memory. The reference is an internal command state, not an external measurement. This continues the project's ideal full-state simulation assumption; no angular-rate observer or physical sensor implementation is introduced. During horizon propagation no future plant state is read.

## Dynamics and numerical choices

`inner_loop_model.py` implements the same continuous rigid-body/inner-loop equations used to drive the existing plant. For command $u=[a_{\rm cmd}^\top,\dot\psi_{\rm ref}]^\top$, desired world force is $F_d=m(a_{\rm cmd}+[0,0,g]^\top)$ and desired rotation $R_d$ uses the plant's exact ZYX construction with yaw $\psi_{\rm ref}$. Its feedforward body rate differentiates only yaw dependence at fixed commanded force.

With $R$ mapping body axes to world, the prediction uses

$$
e_R=\tfrac12(R_d^TR-R^TR_d)^\vee,\qquad
e_\omega=\omega_B-R^TR_d\omega_d,
$$

$$
\tau=\operatorname{clip}(-K_Re_R-K_\omega e_\omega+\omega_B\times J\omega_B,\,-\tau_{\max},\tau_{\max}),
$$

$$
T=\operatorname{clip}(F_d^TR e_3,0,T_{\max}),\qquad
\dot v_W=(T/m)Re_3-[0,0,g]^\top,
$$

$$
\dot\omega_B=J^{-1}(\tau-\omega_B\times J\omega_B),\qquad
\dot\psi_{\rm ref}=u_4.
$$

Position integrates world velocity. ZYX Euler kinematics map body angular velocity to yaw/roll/pitch derivatives; body $\omega_z$ is not substituted for Euler $\dot\psi$.

| Parameter | Shared illustrative value |
|---|---|
| Mass | 1 kg |
| Principal inertia | (0.02, 0.02, 0.04) kg m² |
| Attitude stiffness | (2, 2, 1) N m |
| Attitude damping | (0.35, 0.35, 0.25) N m s |
| Per-axis torque magnitude limit | (0.8, 0.8, 0.3) N m |
| Collective thrust range | 0–25 N |
| Gravity | 9.81 m/s² downward |

These values come from the existing simulation design, not hardware identification or a newly fitted dataset. Neither `mujoco_plant.py` nor `tracking_quadrotor.xml` is changed. The old lag model's API default remains for backward compatibility; its previously fitted time constant remains 0.182514 s. The explicit inner-loop configurations define the continuing research mainline.

The new predictor uses RK4 with five substeps per 0.1 s control interval. The plant retains 2 ms MuJoCo `implicitfast` steps and updates its yaw reference before evaluating each substep's controller. The two discretizations are deliberately distinct and are not claimed to be bitwise equivalent. The model retains Euler singularities at pitch ±90° and piecewise-smooth clipping; the normal prediction constraints bound roll/pitch to ±35°. Derivative tests use regular states away from clipping switches.

For this model only, the MPC enables CasADi's NLP `expand` option. The exact Hessian, IPOPT iteration limit of 250, RK4 equations and all constraints remain unchanged. On the same first three fixed NLPs, expansion preserves iteration counts (27/21/21) and full primal solutions to within 1.78e-15 while reducing subsequent solve times from about 3.44 s to 0.31 s. Derivative evaluation dominated the original cost. These are local benchmark timings, not a real-time guarantee or proof of identical nonconvex solver paths everywhere.

The slow pilot is preserved under `results/inner-loop-20261208/mx-pilot/`. Only team-route region/current naturally stopped at the iteration limit (114 commands, 11.4 s). The other nine saved records were administratively interrupted when switching to expanded computation; `interruption.json` identifies them individually. They are excluded from numerical failure counts and the matched full-matrix comparison. The pilot audit passed 14,646 checks and replayed 349 applied commands with maximum difference 6.94e-18; 6,980 saved prediction transitions had same-model residual at most 1.03e-10. A same-model recurrence audit checks archived NLP consistency, not physical-model correctness.

## Independent command validation

The protocol freezes five 10 s exogenous command sequences: hover and isolated-axis steps for consistency, coupled sinusoid and chirp for validation, and yaw reversal with tilt steps for stress. It checks the existing command/force bounds before execution. Initial altitude is 100 m to avoid floor contacts, and every sample is checked for absence of contact. No car route, MPC objective or parameter fitting is used.

One-step predictions reset from the current true state. A 2 s window initializes only once, then propagates 20 predefined commands without future state resets. The new model additionally uses the current omega and yaw reference; legacy metrics for unrepresented state entries are N/A. All 81 overlapping windows per scenario are included, so they are not independent statistical trials.

Across the three validation/stress scenarios, the frozen five-substep predictor gives:

| Metric | Old lag | New inner loop |
|---|---:|---:|
| One-step velocity RMS vector error | 0.01955 m/s | 0.000545 m/s |
| One-step SO(3) attitude RMS error | 3.4448° | 0.03464° |
| 2 s terminal position RMS vector error | 1.1178 m | 0.004585 m |
| 2 s terminal velocity RMS vector error | 1.1593 m/s | 0.002755 m/s |
| 2 s terminal SO(3) attitude RMS error | 16.8318° | 0.13092° |

Attitude error is the geodesic rotation angle against actual MuJoCo quaternion orientation. The 2 s position maximum drops from 2.5109 m to 0.009187 m on these inputs. Two and ten substeps are separate discretization checks, not used to retune the frozen default. The archive contains 500 real plant steps and 193 parameter/array/source checks; fresh MuJoCo replay matches the stored trajectory exactly.

[Protocol, results and limitations](../results/inner-loop-prediction-20261208/exogenous-commands/README.md) · [Error versus horizon](../results/inner-loop-prediction-20261208/exogenous-commands/prediction-horizons.png)

## Closed-loop comparison protocol

`configs/framing_inner_loop.json` keeps the soft-outer study's costs, bounds, geometry, initial state, horizon, sampling interval, communication seed and three information modes. No braking reserve is enabled. Only the predictor/current feedback changes; controller iteration order places region first to examine the remaining failure promptly. The matrix retains all three objectives and both routes. These routes were already inspected during development and are not a held-out robustness test.

The runner saves current body-rate/reference samples and full future input sequences for the 13-state model. Audits check current-state alignment, every predicted yaw-reference increment against its own input stage, all future input/force limits, the first applied input, and fresh MuJoCo reintegration including the additional internal states. Old nine-state archives and defaults keep their original array layout. The old soft-outer region/current run was rerun through its same 164 accepted steps and all arrays remain bitwise identical.

Completion must be reported separately from visibility/region/area quality. If either run stops, pairwise quality comparisons use only the common duration. Full-record one-step residuals and timing have different trajectory coverage; they cannot by themselves isolate model accuracy or a speed improvement. Physics waits for optimization, so this is offline closed-loop evidence rather than demonstrated real-time execution.

## Separating solver convergence from feasibility

The nested-MX and expanded versions both stop at 11.4 s in team-route region/current. The current state is at 5.711 m altitude with vertical speed −0.736 m/s; it is different from the old lag model's later fast-descent stop. The stopped record is preserved. A subsequent conditional restart reconstructs the previous preferred/core slacks from their minimum values because the archive only saved their horizon maxima. It therefore does not claim to reproduce the original solver iterate exactly.

On that frozen problem, the original shift and two alternative warm starts all reach the 250-iteration limit. Propagating the held terminal state or rolling out all shifted controls from current feedback repairs warm-start dynamics but does not remove the later optimality stagnation. The final iterates have small primal residuals while their stationarity residual remains about 1.7 in the two repaired-start trials; they are rejected and never executed. The last iterations cycle between nearby objective values. Proximity to a torque-clipping boundary is observed, but is not a proven unique cause.

Keeping the original reconstructed warm start, exact Hessian, model, objective, constraints and iteration limit, changing only IPOPT's barrier strategy to `adaptive` solves this frozen NLP in 40 iterations, with stationarity residual 6.82e-13 and maximum constraint residual 6.00e-8. This establishes an accepted solution for that conditional problem, not completion of the original closed-loop task. A separately archived full closed-loop solver-strategy comparison is required before adopting this change.

## Completed comparisons and decision

The full comparison does **not** resolve the remaining failure. Improved prediction accuracy in the separate command test does not establish improved MPC reliability.

| Soft-outer controller configuration | Complete 18 s conditions | Team-route region/current stop |
|---|---:|---:|
| Prior nine-state lag predictor | 17/18 | 16.4 s |
| New 13-state predictor, default monotone barrier | 12/18 | 11.4 s |
| Same new predictor, adaptive barrier | 12/18 | 11.8 s |

For both new matrices, all nine smooth-route conditions and all three team-route oracle conditions complete. All six team-route current/delayed CV conditions stop at `Maximum_Iterations_Exceeded`. Adaptive changes individual stopping times but does not improve the completion count. Its region/current run ends at 5.042 m altitude with vertical speed −2.360 m/s; no failed command is executed. New-model whole-box FOV loss is zero in the twelve completed conditions, but the partial records do not establish subsequent visibility or feasibility.

[Predictor comparison](../results/inner-loop-20261208/comparison.md) uses matched common prefixes for quality and separately reports each run's actual coverage. [Solver-strategy comparison](../results/inner-loop-adaptive-20261208/comparison.md) holds the 13-state predictor and all physical/communication inputs fixed. Exact-Hessian NLP expansion is independently benchmarked; solver timings in the route matrices reflect varying shared-desktop load and do not establish real-time operation. The roughly 0.31 s warm solve in the fixed-input expansion benchmark still exceeds the 0.1 s control interval.

A separate [causal CTRV probe](../results/inner-loop-adaptive-20261208/ctrv-diagnostic/README.md) keeps the region/adaptive controller and matches current CV's effective zero-delay, every-step, no-loss transport. The existing vehicle predictor estimates yaw rate from two past/current headings; it receives no future truth. Over the same full 180 source steps, its 2 s car-position forecast RMSE improves from 3.9274 m to 2.7679 m, but closed loop stops at 11.2 s rather than current CV's 11.8 s. This single diagnostic is outside the two 18-run matrices and is not an adopted fix.

At this historical stage, the prior lag predictor had the highest completion coverage, but its remaining failure was open. This completion comparison does not select the less faithful model as the research direction. The continuing control task is to separate nonlinear solver convergence from reachable/viable hard constraints, preserve exact warm starts and rejected iterates, and assess a bounded smooth inner-loop approximation against the unchanged hard-clipped MuJoCo plant. No global infeasibility or recursive-feasibility proof follows from these optimizer statuses. The later diagnosis linked above follows that direction.

Final verification: 227 tests pass. The two new matrices and the CTRV probe pass **227,126 audit checks with zero errors**; fresh MuJoCo replay reproduces all **5,855 applied commands**, with maximum discrepancy 6.94e-18. The audits also recompute all 117,100 saved prediction transitions using the same predictor. This consistency check is separate from the independent 500-step command-validation experiment. After the final optional-strategy implementation, all 17 arrays in the prior 164-step region/current record remain bitwise identical. Frozen sources, partial records, exact configurations and administrative-interruption annotations are preserved.

## Reproduction

Run from `final_project` and choose fresh output directories:

```sh
.venv/bin/python -m pytest -q
.venv/bin/python scripts/validate_inner_loop_prediction.py --output outputs/inner-loop-validation
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_inner_loop.json --scenario team_route --output outputs/inner-loop/team_route
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_inner_loop.json --scenario smooth_lane_change --output outputs/inner-loop/smooth_lane_change
.venv/bin/python tools/audit_framing_results.py outputs/inner-loop/team_route outputs/inner-loop/smooth_lane_change --output outputs/inner-loop/audit.json
.venv/bin/python scripts/summarize_inner_loop_study.py outputs/inner-loop
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_inner_loop_adaptive.json --scenario team_route --output outputs/inner-loop-adaptive/team_route
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_inner_loop_adaptive.json --scenario smooth_lane_change --output outputs/inner-loop-adaptive/smooth_lane_change
.venv/bin/python tools/audit_framing_results.py outputs/inner-loop-adaptive/team_route outputs/inner-loop-adaptive/smooth_lane_change --output outputs/inner-loop-adaptive/audit.json
.venv/bin/python scripts/summarize_solver_strategy.py outputs/inner-loop-adaptive --monotone outputs/inner-loop
```

The prediction validation archive preserves its exact command recipes and reproduction command. Fresh output paths protect old evidence. A runner exit code 2 indicates at least one partial record, not a complete comparison success.

## Subsequent cold-restart pilot

The [four-condition recovery study](../results/feasibility-restoration-20261208/README.md) completes the region/current team route with two accepted cold restarts while preserving the original objective and constraints. Fixed and region+area remain partial. This is narrower evidence than a full 18-condition improvement; the default remains unchanged.

## Full recovery comparison

The [18-condition recovery matrix](../results/cold-restart-matrix-20261208/comparison.md) confirms 13/18 complete versus the same-model 12/18 without retry. Region/current is the only added completion; five conditions remain partial. Two limited-memory-Hessian frozen-state probes fail and are not adopted. Recovery remains opt-in, with no physical/cost/constraint change. The distinct lag/soft-outer benchmark remains 17/18. Final verification for this round: 232 tests, 113,736 audit checks, and 2,935 reintegrated commands.

## Exact diagnosis and bounded torque regularization

The [subsequent study](nlp-conditioning-and-saturation.md) exactly reproduces all five remaining stopped NLPs. A fixed objective-scale candidate solves zero of five and is retained as a negative result. A bounded 0.001 N m torque regularization in the predictor solves four of five frozen problems and then completes **18/18** closed-loop conditions, versus the hard-predictor baseline's 13/18. The actual MuJoCo plant keeps hard clipping, all physical parameters, costs and constraints unchanged. All 3,240 executed commands pass fresh reintegration; 240 tests and 125,296 audit checks pass. Independent 600-step input validation quantifies the small approximation error. Whole-box FOV losses, soft-outer violations up to 2.611 m and one actual 35.0061-degree attitude sample remain, so completion is not a safety or perfect-framing claim. The accurate 13-state model remains the mainline; the lag model is reference only.
