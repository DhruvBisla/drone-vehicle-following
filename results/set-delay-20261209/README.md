# Set-based MPC with the 200 ms execution package

These four frozen records test region versus region+area on two existing varying-maneuver routes, with the same relative-motion objective, causal CTRV and accurate 13-state drone predictor. Both use application-time alignment, physical-time warm shifts and two-stage input blocking. This is the final bounded numerical extension for the course project; it is not a new solver/physics/weight sweep.

All four complete 18 s, with 89 applied updates each. Area regularization improves lane-change centering, area error and preferred membership; on weave it worsens center/area/preferred-distance metrics and increases command variation. All retain sampled whole-car visibility and stay within the soft outer box. Actual 2 ms hard-state margins are positive throughout initial hover, pending and execution phases, with zero contact or hard actuator exceedance. No universally best objective or real-time/safety guarantee is established.

- [Question-oriented comparison](comparison.md) and [complete metric data](comparison.json).
- [Selected viewpoints](viewpoints.png) / [PDF](viewpoints.pdf), [framing and command variation](framing.png) / [PDF](framing.pdf).
- [Frozen protocol](protocol.json), [readable protocol](../../docs/set-delay-study.md).
- [Independent audit](audit.json), [validation](validation.json), [paired consistency and preferred excursions](matched-consistency.json).
- [Preflight](preflight.log), [full test log](tests.log), [analysis provenance](analysis-manifest.json).
- [Unchanged zero-delay six-case context](../set-objective-20261209/README.md).

## Scope of the comparison

The primary comparison is region versus region+area **within the same 200 ms package**. Comparing to zero delay changes computation latency, update period and admissible future input sequences together; it cannot isolate latency. No old fixed-shot experiment substitutes for these set-objective records.

The shared physical plant, camera, bounds, 13-state dynamics and 0.001 Nm predictor-only torque smoothing are unchanged. The actual plant retains hard torque clipping. All weights/scales and nominal initial conditions match the zero-delay set study. Preferred membership and outer operating region are soft; hard state/actuator limits are separate. Causal CTRV receives each current observation immediately every 100 ms, without loss, beginning with turn rate zero. This is ideal communication, not a noisy/delayed-message robustness result.

Initial hover is [0,0.2) s. Submit steps 0,2,…,176 apply at 2,4,…,178. While waiting, the true 2 ms plant holds the previous applied command. Each submitted 23-state car forecast is frozen; its [2:23] slice gives the 21 application-origin stages. Pending messages never enter that plan. Relative velocity at every stage and terminal uses the same timestamp's drone position, target center, forecast velocity and rate. Future truth is evaluation-only.

The new cooperative subclass constructs Tracking once, adds all-four-channel q2 equalities, then substitutes the objective velocity expression. q1 graph/active/disabled trajectory regressions pass; the complete acceptance gate includes block constraints. Warm-start shifts use application-time origins, external one plus core one stage. All prior numerical source/archive hashes remain unchanged, including the six-case study.

## Main measured tradeoffs

| Route | Objective | Center RMS | Area RMS | Preferred distance RMS [m] | Command-change RMS [m/s³] |
|---|---|---:|---:|---:|---:|
| Lane change | Region | 0.05669 | 0.27571 | 0.12082 | 0.79132 |
| Lane change | Region + area | 0.03743 | 0.17199 | 0 | 0.76480 |
| Weave | Region | 0.09908 | 0.22691 | 0.03489 | 1.41386 |
| Weave | Region + area | 0.12580 | 0.24583 | 0.06751 | 1.58816 |

The shared unguarded evaluation area target is 0.017493216599137724. The guarded optimization reference is 0.017229992083657594; it uses the same guarded depth convention as the optimized area. Both are body-center local-Jacobian ellipsoid approximations, not exact silhouettes. A finite-horizon area term does not guarantee monotonic realized closed-loop area improvement across changing trajectories. Neither a total cost comparison between different objectives nor fixed-point RMSE ranks these set controllers.

Preferred outside means Euclidean distance to the preferred box exceeds 1e-5 m at saved 100 ms samples:

| Case | Outside samples / 181 | First–last sample [s] | Maximum distance [m] |
|---|---:|---:|---:|
| Lane region | 34 | 13.5–16.8 | 0.39626 |
| Lane region + area | 0 | — | 0 |
| Weave region | 8 | 13.5–14.2 | 0.22735 |
| Weave region + area | 10 | 13.3–14.2 | 0.38438 |

The same full/startup 0≤t<4/continuation 4≤t≤18 windows remain frozen. Continuation is not called steady state. Every record completes, so all primary comparisons have equal exposure. The command-change measure uses actual 100 ms held-input differences, including zeros inside a 200 ms hold; it is not measured physical jerk.

## Verification and practical limits

The full regression suite passes 367 tests in 211.61 s. The 14 preflight tests pass in 59.11 s. Both figures were visually inspected after expanding the shared zoom limits to contain all saved extrema; no numerical data changed.

65,032 independent checks cover 720 physical intervals and 36,000 fresh 2 ms steps. All 356 accepted plans satisfy input blocking, maximum residual 1.54e-33. Independent reconstruction of every objective component, terminal factor and optimized slack has maximum discrepancy 1.60e-14. Every recorded input is actually applied at its declared time, and fresh MuJoCo replay matches saved state/attitude/yaw memory.

Global minimum actual altitude/speed/roll-pitch/center-depth margins are 4.12044 m / 9.27943 m/s / 24.57891° / 10.96561 m. Initial-hold, pending-after-apply and no-pending phases are checked separately. Waiting prediction uses 20 ms diagnostic samples; actual bounds use 2 ms replay and interpolated car-center positions. Application-state prediction RMS is 0.000131–0.000227 m and 0.00494–0.00842° SO(3), maximum attitude error 0.02282°. These are predictor-to-MuJoCo measurements, not hardware evidence.

The independent audit can pass incomplete records without calling them successful; no case was incomplete here. No failure or adverse result was discarded. Both route workers ran concurrently offline. Solver medians are about 216–225 ms, and most measured solves exceed even 200 ms on this run. Prescribed delay is imposed independently of walltime; this study does not establish a real-time implementation. Wrapper overhead is not included in solve_ms.

## Reproduction

From `final_project/` with the existing `.venv`:

```sh
.venv/bin/python -m pytest -q
.venv/bin/python scripts/run_set_delay.py --output results/set-delay-reproduction --prepare
.venv/bin/python scripts/run_set_delay.py --output results/set-delay-reproduction --route smooth_lane_change --mode region
.venv/bin/python scripts/run_set_delay.py --output results/set-delay-reproduction --route smooth_lane_change --mode region_area
.venv/bin/python scripts/run_set_delay.py --output results/set-delay-reproduction --route speed_weave --mode region
.venv/bin/python scripts/run_set_delay.py --output results/set-delay-reproduction --route speed_weave --mode region_area
.venv/bin/python tools/audit_set_delay.py results/set-delay-reproduction
.venv/bin/python scripts/summarize_set_delay.py results/set-delay-reproduction
```

Preparation and execution refuse to overwrite existing records. Incomplete numerical runs return exit 2 after preserving evidence. Original `source_snapshot/` and protocol hashes are separate from `analysis_snapshot/` and `analysis-manifest.json`. The 14-case preflight verifies exact composition, active/disabled q1 regression, stage/terminal time alignment, causal bootstrap/history, full objective reconstruction, physical warm alignment and the full q2 acceptance gate.

## Saved states for a possible demo

Each trajectory has 181 actual state samples and 180 held inputs. There are 89 submitted/accepted plans: `solve_steps=0,2,…,176`, `apply_steps=plan_origin_steps=2,4,…,178`. `drone_predictions` is (89,13,21), `control_predictions` (89,4,20), and `car_predictions` (89,21,7). `decisions.json` stores the full 23-state submitted forecast and waiting/plan timestamps. Actual arrays and framing geometry have the same names as the zero-delay set archive. `selected_bearing_rad` is descriptive; there is no fixed requested shot. Predicted plans must not be rendered as actual motion.

`physics-audit.npz` stores dense actual replay; `waiting-errors.npz` separates waiting/application and optimized/held-block errors. `case-audit.json` includes phase margins, objective components, block residuals and all rejected decisions (empty here). No viewer, website, paper, Slides, public deployment or default change is part of this numerical task.
