# Causal forecast transfer to varying vehicle maneuvers

The four-condition follow-up tests whether the constant-turn result transfers when speed and curvature both vary. Causal CTRV improves rear-shot tracking on the two tested routes, but retains oscillating viewpoint error and increases command variation. The controller, weights and physical model are unchanged; this is a forecast comparison, not a new control mechanism or a general robustness result.

## Frozen comparison

The existing `smooth_lane_change` and `speed_weave` routes each receive current CV and causal CTRV, with a fixed rear shot at horizontal range 12 m and height 12 tan 25° above car center. These routes appeared in earlier region-objective studies; they are not new held-out routes. This particular matched fixed-shot forecast comparison is new.

Within each route, initial states and the first applied commands match bitwise. Both information modes receive the current observation every 100 ms with zero delay/loss; prescribed computation latency is zero. CTRV begins with zero turn rate, then uses the wrapped heading difference between consecutive received observations divided by timestamp separation. No future true state, known route radius, analytic acceleration or true turn rate enters either controller.

The accurate 13-state drone predictor, bounded torque smoothing, hard-limited MuJoCo plant, N = 20, 100 ms stages, fixed-reference objective, weights, camera, hard/soft boundaries, solver and 18 s duration remain frozen. Coherent car position, velocity, heading, corners and reference derivatives all use the selected forecast. No oracle, side-shot or shot-transition conditions are added; no weights or solver settings are changed after seeing results.

The predeclared windows are full 0–18 s, startup 0 ≤ t < 4 s and continuation 4 ≤ t ≤ 18 s. Continuation is not steady state on these oscillating routes. State metrics include the final state; input statistics count intervals starting within each window. Every paired quality comparison uses common physical coverage. All four records complete, so every shared duration is 18 s. The generic per-case summaries retain older `transition` and `post` fields from the reusable evaluator; those fields do not define this study's conclusions. [The comparison](../results/forecast-transfer-20261208/comparison.md) and machine-readable windows use the frozen definitions above.

## Offline check before control runs

Analytic acceleration and heading-rate derivatives were evaluated only for design/diagnosis. Over 0–20 s, including the final prediction horizon:

| Route | True yaw-rate range [rad/s] | Maximum absolute yaw acceleration [rad/s²] | Rear-reference maximum speed [m/s] | Ideal reference maximum tilt [deg] |
|---|---:|---:|---:|---:|
| Smooth lane change | −0.18393 to +0.20562 | 0.09017 | 5.8171 | 9.3128 |
| Speed weave | −0.32751 to +0.29434 | 0.22479 | 5.6526 | 17.5943 |

Reference speed, acceleration components, ideal force and tilt stay within the existing nominal bounds in this calculation. It is a kinematic check, not a guarantee of nonlinear closed-loop feasibility. Both routes vary speed and curvature, so this study does not isolate a pure-curvature mechanism.

An independent, pre-run forecast evaluation covers all 180 possible submissions, regardless of subsequent control success:

| Route | Forecast | Car 2 s endpoint RMS [m] | Shot 2 s endpoint RMS [m] |
|---|---|---:|---:|
| Smooth lane change | CV | 1.1394 | 1.6287 |
| Smooth lane change | CTRV | 0.5056 | 1.1471 |
| Speed weave | CV | 1.4755 | 2.6842 |
| Speed weave | CTRV | 0.9789 | 2.4071 |

The causal turn-rate estimate closely follows the instantaneous rate after bootstrap, but prediction holds that rate and horizontal speed constant for the next 2 s. Future rate/speed variation therefore remains unmodeled. Accurate current-rate estimation does not establish accurate future trajectory prediction. Shot-reference forecast error and closed-loop bearing error are different metrics and need not improve proportionally. Startup shot endpoint RMS is slightly worse with CTRV on both routes; full time histories are retained rather than selecting only favorable intervals.

## Closed-loop results

| Route | Forecast | Full bearing RMS [deg] | Continuation bearing RMS [deg] | Full position RMS [m] | Full common-area RMS |
|---|---|---:|---:|---:|---:|
| Smooth lane change | CV | 6.0879 | 6.1686 | 1.2790 | 0.01906 |
| Smooth lane change | CTRV | 2.4370 | 2.1517 | 0.5219 | 0.01631 |
| Speed weave | CV | 9.2625 | 10.0762 | 1.9529 | 0.07207 |
| Speed weave | CTRV | 4.4239 | 4.5705 | 0.9839 | 0.06179 |

Full bearing RMS falls by about 60.0% and 52.2%, respectively. This is smaller than the previous constant-radius improvement and leaves appreciable time-varying errors. CTRV does not beat CV at every instant. All four runs keep the whole car inside the 100 ms-sampled FOV, and all sampled soft outer-region excursions are zero. Area uses the original common rear ellipsoid-area target; it is not a rendered silhouette or a newly normalized objective.

The improvement costs more command variation:

| Route | Acceleration-command change RMS [m/s³] | CV | CTRV |
|---|---|---:|---:|
| Smooth lane change | Full | 0.6544 | 2.5550 |
| Smooth lane change | Startup | 1.1003 | 5.2977 |
| Smooth lane change | Continuation | 0.4525 | 0.6119 |
| Speed weave | Full | 1.2095 | 3.4512 |
| Speed weave | Startup | 1.4044 | 6.3518 |
| Speed weave | Continuation | 1.1478 | 1.9458 |

These values are RMS norms of consecutive commanded-acceleration differences divided by 100 ms, including initial hover as the previous command. They are not measured physical jerk. Command variation also increases after startup; the entire increase cannot be assigned to learning the initial turn rate. Yaw-command change statistics are preserved in `comparison.json`.

Minimum actual tilt margin decreases from 28.563° to 15.648° on lane change, and from 23.868° to 13.928° on weave. Every recorded hard-state margin remains positive in fresh 2 ms physical replay. Across all four records, minima are altitude 4.33910 m, speed 9.07860 m/s, roll/pitch 13.92805° and center depth 11.63244 m. Hard actuator bounds hold; there are no contacts. Center depth between saved control samples uses the existing linear interpolation of car positions. These are sampled finite-run checks, not continuous safety guarantees.

[Tracking and rate figure](../results/forecast-transfer-20261208/tracking.png) shows signed bearing/position error from saved MuJoCo states and the separate offline rate diagnostic. [Camera and forecast figure](../results/forecast-transfer-20261208/framing.png) shows actual framing and the exogenous shot-endpoint errors. Both include the complete time histories; no event window was chosen after observing results.

## Effective settings and validation

`protocol.json` and original per-case configuration retain baseline `information_modes=[current_state_cv]` and communication delay 2 / publication 2 / drop 0.1. The new runner explicitly injects the actual channel; effective settings in every report and validation are delay 0, drop 0, publication every step, message age 0 and prescribed computation delay 0. The result's `information_mode` and communication log identify current CV or causal CTRV. A CV packet may log an estimated source yaw rate, but its forecast does not use that rate; the independent audit checks this distinction.

The four records pass 40,764 independent checks over 720 control intervals and 36,000 physical substeps. The full suite passes 324 tests. The audit rebuilds coherent CV/CTRV forecasts and shot derivatives, checks received observations, timestamps, actual applied controls, slew/warm memory, residual gates, predicted dynamics/constraints, image geometry and fresh physical replay. Preflight checks analytic derivatives, original/new CV bitwise regressions for both routes, identical packet histories/first forecasts, and deliberate forecast corruption detection. Test-suite status and source/evidence hashes are in [validation](../results/forecast-transfer-20261208/validation.json).

All four numerical runs were launched as concurrent offline jobs. Median solver walltimes are approximately 111–112 ms, with p95 117–140 ms and initialization maxima around 3.1 s. These measurements include machine contention, exclude wrapper overhead and do not demonstrate real-time scheduling. Prescribed latency zero does not mean the implementation runs in real time.

## Reproduction and decision

Use a new archive directory to retain the first results:

```bash
.venv/bin/python scripts/run_forecast_transfer.py --output results/forecast-transfer-repeat --prepare
```

Execute each of the four pairs of `ROUTE` (`smooth_lane_change`, `speed_weave`) and `MODE` (`current_cv`, `causal_ctrv`), then audit and summarize:

```bash
.venv/bin/python scripts/run_forecast_transfer.py --output results/forecast-transfer-repeat --route ROUTE --mode MODE
.venv/bin/python tools/audit_forecast_transfer.py results/forecast-transfer-repeat
.venv/bin/python scripts/summarize_forecast_transfer.py results/forecast-transfer-repeat
.venv/bin/python -m pytest -q
```

The bounded transfer check is complete. CTRV is a supported candidate for reducing requested-shot error in these tested noiseless, immediate-information maneuvers, with larger command variation and residual errors explicitly retained. This does not validate delayed/noisy CTRV, all possible curvature changes, hardware accuracy or global safety. No automatic default switch, new smoothing mechanism, tuning sweep, paper/Slides edit or site publication follows this result. Prior timing, pattern and constant-turn archives remain frozen.
