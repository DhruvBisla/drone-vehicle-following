# Outer-region feasibility experiment

The preceding [framing-objective study](framing-objectives.md) stopped in five causal team-route conditions at 11.0–12.3 s. At the saved stopping states, increasing the iteration limit did not recover a solution, while relaxing only the outer following box did. This experiment keeps that box's coordinates and adds an explicit soft mode to test its role in the stops.

The default controller and `configs/framing_objectives.json` retain hard outer constraints. The new `configs/framing_soft_outer.json` changes only the outer constraint policy and declares its penalty. All three objectives—fixed reference, preferred region, and preferred region plus image area—are tested under both policies. The MuJoCo plant, camera, car, initial condition, reference, other costs, input limits, predictor, horizon, timestep, packet parameters and seed are shared.

## Recorded decision

The completed development comparison contains 72 records: four policies × two routes × three objectives × three information modes. Soft outer recovers four of the original five stopped conditions. Region/current CV remains partial; neither added braking reserve solves it. Keep the soft-outer option available, preserve the original default, and do not adopt either reserve variant as an established improvement.

| Policy | Full 18-second runs | Region/current team-route stopping time |
|---|---:|---:|
| Hard outer | 13/18 | 11.0 s |
| Soft outer | 17/18 | 16.4 s |
| Soft outer + hard braking reserve | 17/18 | 15.9 s |
| Soft outer + penalized braking reserve | 17/18 | 16.4 s |

[Hard/soft comparison](../results/outer-feasibility-20261208/README.md) · [Hard reserve comparison](../results/outer-feasibility-20261208/braking-comparison.md) · [Penalized reserve comparison](../results/outer-feasibility-20261208/reserve-penalty-comparison.md)

All nine smooth-route conditions complete under every policy with zero sampled whole-box FOV loss. On the team route, completion comes with actual outer-region departures of up to 2.896 m under soft outer and unresolved framing losses. These are development routes and one packet-loss seed; this is not a held-out robustness result.

Validation: **163 tests pass**. Three independent audits pass **395,827 checks with zero errors**, reintegrating **12,591 applied control steps** from all 72 records through fresh MuJoCo plants. Predicted stage/face constraints and saved slacks are checked separately from actual violations. [Validation summary](../results/outer-feasibility-20261208/validation.json) links the audits and regression evidence. Numerical sources are frozen separately for each implementation stage; audit source hashes identify which checker was used. Re-auditing historical archives after source changes requires the corresponding source snapshot, not the latest working-tree source.

## Constraint and cost

In the car-center frame, let $r=R_z(\psi_c)^\top(p_d-p_{c,\mathrm{ground}}-[0,0,0.75]^\top)$, in meters. The original outer box remains

$$
\underline r=(-25,-12,3)^\top,\qquad\overline r=(-3,12,15)^\top.
$$

Hard mode imposes $\underline r\le r\le\overline r$. Soft mode replaces only these inequalities, at each predicted stage, by

$$
r\le\overline r+\eta^+,\qquad-r\le-\underline r+\eta^-,\qquad\eta^\pm\ge0.
$$

The six slacks have units of meters and order $(+x,+y,+z,-x,-y,-z)$. Their additional cost is

$$
J_{\mathrm{outer}}=1000\sum_{j=1}^{N}\left(\mathbf1^\top\bar\eta_j+\bar\eta_j^\top\bar\eta_j\right),\qquad
\bar\eta_j=\frac{[\eta_j^+;\eta_j^-]}{1\ \mathrm m}.
$$

This penalty is separate from the preferred-region position loss and from the original distance/FOV/depth slacks. It has no extra terminal multiplier. The weight 1000 is an explicit first design choice, selected before the full rerun, not an identified physical constant or a proven exact-penalty threshold. The bounds are not silently expanded. The soft outer box describes a penalized operating region, not a hard safe set.

Acceleration/yaw-rate bounds, desired-force magnitude and tilt cone, predicted speed/attitude/altitude limits, and the 1 m minimum predicted car-center optical depth stay hard. Original ground-point separation and eight-corner visibility/depth constraints retain their existing soft slacks. In particular, once the outer box is soft, its previous implied minimum ground-point separation of about 4.802 m no longer follows. Observed separation must be reported directly; it is neither collision clearance nor a guarantee.

The full $6\times N$ accepted outer-slack array is logged at every solve. Rejected solves do not change the applied action or accepted warm start, and no rejected/debug iterate is executed. This implementation adds no fallback controller or global/recursive feasibility guarantee.

## Frozen-state checks and matched rerun

At all five original stopping states, the soft candidate solves with the unchanged 250-iteration limit. Maximum predicted single-face slack ranges from 0.0044 to 0.6923 m; all five minimum predicted center depths exceed 5.47 m. These are diagnostic solves with the previous applied command preserved, but a fresh initialization: the old full input/slack warm start was not archived. Their commands were not applied. See [the saved cases](../results/outer-feasibility-20261208/frozen-failures/summary.json).

The closed-loop comparison restarts each condition from the shared original initial state. It reruns both hard and soft policies on the team route and smooth lane change, under current CV, delayed CV and oracle information: 36 requested 18-second runs. Oracle remains a diagnostic benchmark. Both routes and the delay/loss seed have already been inspected, so this is a development comparison.

Report completion separately from tracking performance. For a hard/soft pair with unequal duration, compare image/region/area errors only over their common prefix; report full soft-run values with their own coverage. Actual outer violation is the Euclidean distance to the box. Predicted outer slack is a per-face quantity; they are not interchangeable. Both are reported, along with actual separation, visibility, altitude, speed and center depth.

The four route/policy processes overlap on a shared desktop. Solve timing is descriptive and simulation waits for optimization; this does not establish real-time 10 Hz control or robustness to compute delay.

## First comparison: outer softening alone

All 36 records are saved: hard completes 13/18, soft completes 17/18. The five original hard failures reproduce at exactly their original stopping steps. All arrays from all 18 hard reruns match the earlier archive bitwise. Four previously stopped conditions now complete 18 s. Region/current CV passes its old 11 s stop but stops at 16.4 s, so softening alone does not resolve every full run.

| Original failed condition | Hard duration | Soft duration | Soft observed box outside FOV | Soft maximum actual outer distance |
|---|---:|---:|---:|---:|
| Fixed / delayed CV | 12.0 s | 18.0 s | 31.5% | 0.349 m |
| Region / current CV | 11.0 s | 16.4 s, stopped | 27.9% | 2.428 m |
| Region / delayed CV | 12.3 s | 18.0 s | 11.6% | 2.896 m |
| Region + area / current CV | 11.1 s | 18.0 s | 4.4% | 0.979 m |
| Region + area / delayed CV | 12.0 s | 18.0 s | 8.8% | 1.295 m |

The soft quality columns describe each row's stated observed duration, not a hard-versus-soft performance difference. Use the [18 common-prefix comparisons](../results/outer-feasibility-20261208/README.md) for matched quality comparisons. All nine smooth-route runs complete under both policies with zero sampled whole-box loss. The [trajectory figure](../results/outer-feasibility-20261208/failure-trajectories.png) shows where the original box is crossed.

The independent [hard/soft audit](../results/outer-feasibility-20261208/audit-hard-soft.json) passes 163,544 checks across 36 records, including fresh MuJoCo reintegration of all 6,148 applied steps. The audit checks each accepted outer face against its own stage slack. The [hard regression](../results/outer-feasibility-20261208/hard-regression.json) and hash-verified `source_snapshot/` preserve the first implementation.

## Follow-up: vertical stopping reserve

At the new region/current stop, world altitude is 2.895981 m and vertical velocity is −3.362494 m/s. [Cold 250/2,000-iteration and expanded-outer diagnostics](../results/outer-feasibility-20261208/soft-stop-diagnosis-first/summary.json) all remain rejected, with the largest residuals in initial altitude and vertical dynamics. This is consistent with insufficient downward stopping distance above the unchanged 2 m floor, not a proof of global infeasibility.

A separately configured candidate, `configs/framing_soft_outer_braking.json`, adds the following hard predictive reserve on stages 1…N, including the terminal state:

$$
d(v_z)=\tfrac12\left(\sqrt{v_z^2+(0.01\ \mathrm{m/s})^2}-v_z\right),\qquad
z-2\ \mathrm m-0.5\ \mathrm m-\frac{d(v_z)^2}{2(3\ \mathrm{m/s^2})}\ge0.
$$

Here $z$ and $v_z$ are world drone altitude and vertical velocity, not car-relative coordinates. Smooth $d$ slightly overestimates $\max(-v_z,0)$ and has finite derivatives at zero. The 0.5 m buffer and 3 m/s² deceleration are heuristic design choices; the latter is not proven available braking authority under every attitude or model error. Initial-state margin is observed but not constrained. Actual plant margin is evaluated separately from the predicted constraint.

At the already failed state, this reserve would require about 4.3844 m altitude, leaving a margin of −1.4884 m. It is therefore tested by restarting from the original initial condition to avoid entering that state, not by claiming to recover a nonviable frozen state. The second comparison retains all 18 soft-only records and tests the same 18 conditions with this one additional guard.

The hard reserve itself produces a new region/current stop at 15.9 s, earlier than soft-only's 16.4 s. Actual altitude remains 4.857622 m, but vertical speed is −4.214761 m/s and actual reserve margin is −0.603088 m. The preceding accepted one-step prediction was 4.880987 m and −3.779666 m/s: actual vertical velocity differs by −0.435095 m/s in one step. See [the saved mismatch](../results/outer-feasibility-20261208/braking-stop-mismatch.json). This is a prediction/plant mismatch and hard-reserve recovery problem; it is not physical contact with the 2 m floor. The guard is not adopted as a successful feasibility fix.

The final candidate retains exactly the same reserve parameters but softens the additional reserve. For each future stage it introduces a nonnegative slack $\zeta_j$ in meters, constrains $m_j+\zeta_j\ge0$ where $m_j$ is the raw reserve margin above, and adds $1000[\zeta_j/(1\ \mathrm m)+(\zeta_j/(1\ \mathrm m))^2]$ to the cost. The original 2 m altitude constraint remains hard. This tests whether anticipatory braking with tolerance for transient model error avoids creating another unrecoverable hard boundary. Raw predicted margins, every stage's slack and realized margins must be reported separately. No further weight search is part of this comparison.

The penalized reserve accepts a cold solve at the hard guard's 15.9 s stopping state in 61 iterations, with 0.696435 m maximum reserve slack; [that counterfactual](../results/outer-feasibility-20261208/frozen-braking-stop/summary.json) is not executed. In closed loop, however, region/current still stops at 16.4 s: world altitude 2.967504 m, vertical velocity −3.420668 m/s, actual reserve margin −1.482667 m. [Further frozen solves](../results/outer-feasibility-20261208/final-stop-diagnosis/summary.json) fail at both 250 and 2,000 iterations, including with expanded outer bounds. It is therefore not a successful full-run fix. The final candidate also increases team/current whole-box loss for fixed-reference tracking (7.7% under soft outer alone versus 23.2% with penalized reserve) and region+area (4.4% versus 11.6%), over complete 18 s records. There is no basis to adopt it as a general improvement.

The four originally stopped conditions that complete under soft outer are retained as positive evidence; region/current remains unresolved. Keep soft outer as a separate research configuration and both reserve variants as diagnostic experiments. The next implementation should first examine reduced-model versus actual MuJoCo response during rapid yaw/tilt/input changes, then design model-error margins or feasibility recovery using that evidence. Increasing penalties or adding more uncalibrated hard guards is not supported by this comparison. None of the variants changes the plant or claims robust safety.

An independent [one-step mismatch diagnosis](../results/outer-feasibility-20261208/model-mismatch-diagnosis.json) compares every accepted stage-1 prediction with the next actual state in the region/current condition. Predicted stage 0 aligns with the actual starting state to 1.58e-32, excluding an obvious step-index shift. Across the three longer soft-outer variants, maximum one-step vertical-speed errors are 0.360–0.435 m/s, yaw errors 31.44–31.65°, and roll errors 26.18–26.80°. Yaw differences are wrapped. The four policies have almost identical error statistics over their common first 110 steps; different full-duration scores cannot identify policy quality or a particular causal mechanism. These recorded later-transition errors make model calibration and validation on separate trajectories the supported next step.

## Reproduction

The December 8 [inner-loop prediction follow-up](inner-loop-prediction.md) completed independent command validation, two additional 18-condition matrices and a causal CTRV probe. Prediction error improved substantially on the predefined commands, but both new MPC matrices completed only 12/18, compared with soft outer's 17/18. Adaptive IPOPT solved one frozen stopping problem without fixing full-route completion. These are retained negative comparisons; the earlier default and plant remain unchanged.

Run from `final_project`, using fresh output directories:

```sh
.venv/bin/python -m pytest -q
.venv/bin/python tools/diagnose_framing_failures.py results/framing-20261208/team_route --soft-outer-weight 1000 --output outputs/outer-frozen
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_objectives.json --scenario team_route --output outputs/outer/hard/team_route
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_objectives.json --scenario smooth_lane_change --output outputs/outer/hard/smooth_lane_change
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_soft_outer.json --scenario team_route --output outputs/outer/soft/team_route
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_soft_outer.json --scenario smooth_lane_change --output outputs/outer/soft/smooth_lane_change
.venv/bin/python scripts/summarize_outer_feasibility.py outputs/outer
.venv/bin/python tools/audit_framing_results.py outputs/outer/hard/team_route outputs/outer/hard/smooth_lane_change outputs/outer/soft/team_route outputs/outer/soft/smooth_lane_change --output outputs/outer/audit.json
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_soft_outer_braking.json --scenario team_route --output outputs/outer/soft_braking/team_route
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_soft_outer_braking.json --scenario smooth_lane_change --output outputs/outer/soft_braking/smooth_lane_change
.venv/bin/python scripts/summarize_braking_study.py outputs/outer
.venv/bin/python tools/audit_framing_results.py outputs/outer/soft_braking/team_route outputs/outer/soft_braking/smooth_lane_change --output outputs/outer/audit-braking.json
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_soft_reserve.json --scenario team_route --output outputs/outer/soft_braking_penalty/team_route
.venv/bin/python scripts/run_tracking_experiment.py --config configs/framing_soft_reserve.json --scenario smooth_lane_change --output outputs/outer/soft_braking_penalty/smooth_lane_change
.venv/bin/python scripts/summarize_braking_study.py outputs/outer --baseline soft_braking --candidate soft_braking_penalty --prefix reserve-penalty
.venv/bin/python tools/audit_framing_results.py outputs/outer/soft_braking_penalty/team_route outputs/outer/soft_braking_penalty/smooth_lane_change --output outputs/outer/audit-reserve-penalty.json
```

Runner exit code 2 means at least one condition stopped; it preserves partial records and continues other conditions. Full-slack and independent geometry/plant audits are required to interpret accepted trajectories. A rejected NLP is not a proof of global infeasibility; an accepted soft trajectory is not evidence that the original hard box was satisfied.
