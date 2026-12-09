# Causal forecast with 200 ms execution delay

All four planned rear-shot records complete 18 s with 89 applied updates each. Within the same application-aligned, physically shifted warm-start and input-blocked controller, causal CTRV improves tracking relative to current CV on both tested routes. Weights, physical parameters and physical bounds are unchanged. Control variation grows and substantial residual viewpoint error remains.

| Route | Forecast | Full bearing RMS [deg] | Continuation bearing RMS [deg] | Full position RMS [m] | Full area RMS |
|---|---|---:|---:|---:|---:|
| Smooth lane change | CV | 6.8941 | 6.9838 | 1.4511 | 0.02542 |
| Smooth lane change | CTRV | 3.5711 | 3.2093 | 0.7631 | 0.02062 |
| Speed weave | CV | 10.6232 | 11.5978 | 2.2486 | 0.10025 |
| Speed weave | CTRV | 6.5532 | 6.8460 | 1.4438 | 0.08654 |

Full means 0–18 s, startup is 0≤t<4 and continuation is 4≤t≤18. Continuation is not steady state. Whole-car FOV loss and soft outer departures are zero at the saved 100 ms samples. The original common rear ellipsoid-area target remains unchanged. All four records have equal duration; common-prefix metrics are also preserved to handle potential failures transparently.

- [Complete matched table and zero-delay context](comparison.md), [machine-readable metrics](comparison.json)
- [Saved tracking and image-area PNG](tracking.png) / [PDF](tracking.pdf)
- [Waiting prediction and actual tilt PNG](timing.png) / [PDF](timing.pdf)
- [Frozen protocol](protocol.json), [audit](audit.json), [validation](validation.json), [analysis provenance](analysis-manifest.json)
- [NPZ/event schema for the separate demo](demo-schema.md)

## What the combination does

`PatternScheduleMPCController` composes the existing `PatternMPCController` and `ScheduleMPCController` through cooperative `super`. The shared Tracking constructor runs once. Schedule adds the existing input-block equalities; Pattern substitutes only the position/velocity reference parameters in the existing fixed objective. No new dynamics, cost, solver or warm-start rule is introduced.

Every input block has two 100 ms stages with identical values in all four channels: [0,2), [2,4), …, [18,20). Thus N = 20 has a complete final block. This adds equalities and reduces the feasible input-sequence set relative to the unblocked zero-delay context; it is not an unchanged-optimization-constraints comparison. The complete residual gate includes all 40 new equality rows.

At each submission, only current feedback and received vehicle observations are available. The old committed input propagates all 13 drone states through the prescribed 200 ms wait, including body angular velocity and persistent yaw reference. The pending plan cannot read later messages or future true states. Its car forecast contains N+d+1 = 23 states, starting at submission; slicing [2:23] supplies the 21 application-origin states needed by the N = 20 controller. Pattern references use those absolute timestamps and the same coherent car forecast.

The actual hard-limited MuJoCo plant continues at 2 ms while the old command is held. Initial hover occupies [0,0.2) s. Submission indices are 0,2,…,176 and application indices 2,4,…,178; the final applied command covers intervals 178 and 179. There is no pointless final solve. Messages are polled every 100 ms, including while a solve is pending, but each submission's parameters remain frozen.

Warm starts advance by the two-stage difference between application origins: the existing wrapper shifts every relevant warm/slack array by one stage and the core shifts once. Terminal columns repeat; no projection or new initialization is added. The slew cost uses the actual held input, and the wrapper restores it in `finally`, including rejected-solve paths.

## Effective information and comparison scope

Both CV and causal CTRV receive current state every 100 ms with communication delay 0, loss 0, publication every step and message age 0 at submission. Computation wait and application cadence are both 200 ms. CTRV estimates turn rate only from consecutive received headings/timestamps, beginning with zero rate. Source-history equals received-history only under this experiment's immediate/no-loss setup.

Original cfg `information_modes=[current_state_cv]` and communication delay2/pub2/drop0.1 are retained baseline provenance; the injected channel overrides those settings. Effective settings are explicit in every summary, protocol, comparison and validation. CV may log a source rate but does not use it in its forecast. Increasing CTRV forecast length from 20 to 22 stages changes its prediction-length/end-time metadata, while source/delivery history and the original prefix remain unchanged.

The primary contrast is CV versus CTRV **within the same 200 ms package**. The previous zero-delay transfer archive is context only: moving from it to this study changes latency, update cadence and blocking together. The difference cannot be assigned solely to latency. Both routes were previously used and vary speed as well as curvature; this is neither a held-out-route claim nor a pure-curvature isolation.

## Tracking costs and physical checks

CTRV full bearing RMS is lower by about 48.2% on lane change and 38.3% on weave. It does not outperform CV at every instant and does not eliminate forecast/closed-loop error. Full acceleration-command-change RMS rises from 0.8058 to 3.3130 m/s³ and from 1.5635 to 4.6352 m/s³. During continuation, it rises from 0.6203 to 0.8832 and from 1.5301 to 2.9827 m/s³. These statistics use actual 100 ms held-input differences, including zero differences inside each 200 ms hold; they are not measured physical jerk.

Fresh 2 ms replay gives positive sampled altitude, speed, roll/pitch and center-depth margins throughout all waiting/application phases. Global minima are 4.33920 m, 8.98877 m/s, 14.54965° and 11.42917 m, respectively. Minimum tilt margin decreases from CV 29.0609° to CTRV 16.2298° on lane change, and 24.5080° to 14.5497° on weave. Hard actuators remain bounded; there are no contacts. Center-depth replay interpolates saved car positions between 100 ms samples. Finite sampled checks are not a continuous safety guarantee.

The committed-input drone prediction remains close to actual hard-plant evolution. Application position RMS ranges from 0.000136 to 0.000441 m, and attitude RMS from 0.00499° to 0.01798°. Maximum attitude error is 0.1023°. These are waiting-endpoint drone-state errors, not car-forecast errors or hardware accuracy. Waiting predictions sampled at 20 ms are diagnostic; their constraints are not enforced by a new NLP segment. Actual bounds are independently checked every 2 ms, including the initial hold and old-command execution while another result is pending.

All 356 accepted plans satisfy the block equalities, with maximum saved residual approximately 7.70e−34. Independent audit passes 35,464 checks over 720 control intervals / 36,000 physics substeps. The full suite passes 334 tests in 143.58 s. All source snapshots and earlier archives remain unchanged. See validation for evidence hashes. All first outcomes are retained; none of the four numerical records failed, and the separate preflight test failure described below is also preserved.

Preflight checks cover q1/q2 graph equivalence to direct composition, q1 original-array regression, forecast-length/history compatibility, all four short-run schedules, waiting propagation, absolute pattern references, block-preserving warm tails, detection of a later-packet substitution and rejection of a violated new equality by the complete residual gate. An initial test incorrectly required prediction-length metadata to stay identical after extension; its failure log is retained. The assertion was corrected to distinguish the intentional length/end-time change from unchanged observation history. Channel logic was not changed to satisfy that test.

All four numerical jobs ran concurrently offline. Solver walltimes include machine contention and exclude wrapper overhead. `comparison.json` separates nominal 100 ms and prescribed 200 ms exceedance fractions. They do not prove real-time execution, and prescribed latency is not obtained by replaying desktop solve duration. Physical parameters remain illustrative; no hardware sim-to-real claim is made.

## Reproduction

Use a new output directory:

```bash
.venv/bin/python scripts/run_forecast_delay.py --output results/forecast-delay-repeat --prepare
```

Run each combination of `ROUTE` (`smooth_lane_change`, `speed_weave`) and `MODE` (`current_cv`, `causal_ctrv`), then audit and summarize:

```bash
.venv/bin/python scripts/run_forecast_delay.py --output results/forecast-delay-repeat --route ROUTE --mode MODE
.venv/bin/python tools/audit_forecast_delay.py results/forecast-delay-repeat
.venv/bin/python scripts/summarize_forecast_delay.py results/forecast-delay-repeat
.venv/bin/python -m pytest -q
```

This four-condition numerical task is complete. No extra delay, weights, mechanisms or default switch are added. Source/analysis snapshots and complete first outcomes remain available. The separate project chat owns the requested demo and course materials; it should use these audited actual states and distinguish command submission from application. This numerical phase does not edit the website, viewer, paper or Slides.
