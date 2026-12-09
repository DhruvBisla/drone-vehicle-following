# Turning viewpoint bias: forecast diagnosis and causal repair

The frozen pattern study kept the entire car visible but missed the requested steady turning viewpoint by about12–13°. This follow-up changes only the coherent vehicle forecast. The accurate13-state drone predictor, physical MuJoCo plant, camera, fixed-reference objective, weights, bounds, solver, steady shots and initial conditions stay unchanged. Existing default behavior and earlier archives remain intact.

The experiment is limited to three steady shots on the same constant-radius route: rear0°, left+30° and right−30°, horizontal radius12m and height12tan25° above car center. Each record lasts18s at100ms control intervals; post metrics use12–18s. Initialization is nominal level look-at with car velocity and zero body rate, not an exact turning equilibrium. All first results are retained; no weight tuning follows the outcomes.

## Physical diagnosis

For a fixed car-frame offset r and car heading ψ, the world reference is p_ref=p_car+R(ψ)r. Its velocity must include the rotating offset:

```text
v_ref = v_car + R(ψ) ω J r
J [x,y,z] = [-y,x,0]
```

The existing reference derivative implements this term correctly. Under current-CV prediction, however, future heading is frozen, so predicted ω is zero. On this route the true turn rate is4/18rad/s; the missing rotating-offset speed has magnitude12×4/18=2.666667m/s for all three shots. This is a forecast assumption, not a missing chain-rule term in the pattern implementation.

The saved rear trajectory settles at approximately(−11.67557,2.55761,5.59681)m in the car frame. Its relative velocity agrees closely with rotation of that displaced offset: the residual RMS is0.000956m/s. Thus the error is a persistent displaced circular-following state, not simply an unfinished startup transient.

At12s, the current-CV car2s endpoint error is1.768045m; including the desired rotating offset gives shot endpoint errors3.528798/3.776015/3.955320m for rear/left/right. The old one-step drone position error is only about0.00007–0.00012m. That local comparison motivates a vehicle-forecast intervention but does not prove small drone error over an entire horizon or uniquely explain the closed-loop bias.

[Read-only numerical diagnosis](../results/turning-diagnosis-20261208/read-only-diagnosis.json) also preserves a partial decomposition of the original CV objective at12s. Shared distance/FOV/depth slacks were not fully archived, so these terms are not the complete objective. The tiny negative reconstructed outer-slack contribution comes from solver-tolerance-sized negative saved slacks; it is retained as numerical evidence, not interpreted as a physical reward. No hindsight true-turn objective is substituted for the solver's own cost.

## Frozen causal comparison

Three oracle records use the exact future route as an explicitly noncausal diagnostic. They coherently change predicted car position, velocity, heading, corner geometry and the resulting reference position/transport velocity. Oracle is not an implementable controller or a deployable information source.

The protocol then permits causal CTRV only if all three oracle records finish and reduce post bearing RMS by at least75% relative to matching CV records. This preselected engineering gate is not a statistical significance test. Causal rear must independently pass the same improvement threshold and have no worse sampled actual hard-state violations than oracle rear before left/right are run.

CTRV estimates turn rate as the wrapped difference of the two most recent received headings divided by their timestamp separation. It integrates current measured position and world velocity with that rate, rotating velocity consistently with heading. The first rate is zero because no earlier observation exists. No radius, route identifier, true turn rate or future route state enters the estimator. The original shared-CTRV implementation is reused through an explicit forecast-channel injection; the execution loop otherwise matches the frozen original loop.

In this experiment every current observation is immediately delivered. Therefore the transmitter's two source observations are also the receiver's received history. This equivalence is specific to zero delay/loss and publication at every control interval; it must not be assumed under different communication settings.

### Effective settings and retained configuration fields

| Case | Actual forecast source | Actual communication | Computation timing |
|---|---|---|---|
| Reused current CV | Current measured state, constant world velocity and heading | Every100ms; delay0, drop0, publish_every_steps1 | Prescribed latency0 |
| Oracle | Exact true future route, diagnostic only | Explicit oracle adapter; source age0 | Prescribed latency0 |
| Causal CTRV | Current and previous received observations; bootstrap rate0 | Every100ms; delay0, drop0, publish_every_steps1 | Prescribed latency0 |

The frozen `protocol.json` and per-record `summary.json` retain the original configuration, including `information_modes=[current_state_cv]` and communication delay2/publication2/drop0.1. In this runner these fields are **overridden by the explicitly injected channel**. They are baseline provenance, not the effective experimental settings. The result's `information_mode`, saved communication events and `effective_forecast_settings` in comparison/validation identify what actually ran. This is not a delayed/lossy communication experiment.

## Results and limits

The [matched table](../results/turning-diagnosis-20261208/comparison.md) reports all nine records: three reused CV, three oracle and three causal CTRV, including startup/full/post bearing error, position error, whole-car FOV, common-target area error, actual physical margins and solver runtime. [Bearing curves](../results/turning-diagnosis-20261208/bearing.png) retain the signed bias and requested angle; [camera curves](../results/turning-diagnosis-20261208/framing.png) retain image-size and FOV tradeoffs. The lower bearing panels are explicitly zoomed and clip large CV bias/startup; upper panels show the full trajectory.

All six new records complete18s. Post12–18s bearing RMS is:

| Shot | Current CV [deg] | Oracle, noncausal [deg] | Causal CTRV [deg] | CTRV reduction vs CV |
|---|---:|---:|---:|---:|
| Rear | 12.3558 | 0.34124 | 0.34124 | 97.24% |
| Left | 12.6039 | 0.18670 | 0.18670 | 98.52% |
| Right | 12.8571 | 0.44419 | 0.44419 | 96.55% |

Causal post position RMS is0.1010/0.0422/0.1584m, compared with2.5781/2.6247/2.7555m under CV. A remaining nonzero error is compatible with competing position/velocity/camera/control costs and nonlinear closed-loop behavior; this experiment does not isolate each residual contributor. Correcting the vehicle forecast is a major cause of the measured improvement, not proof that every source of bias has been eliminated.

Causal startup0–4s bearing RMS is3.2263/3.1943/3.3339°, greater than oracle2.7933/2.7522/2.8827°. Its first forecast is CV, while subsequent car2s endpoint error is approximately7.59e−15m on this exact constant-turn route. Including bootstrap, endpoint RMS is0.131782m versus1.768045m for CV. The startup cost of learning turn rate is retained.

The causal results and bootstrap differences are preserved in the matched table. A constant-radius route is exactly favorable to the CTRV assumption. Agreement with oracle after bootstrap is expected from a correct causal estimate of a constant rate and is not evidence that future truth was accessed. No claim is made about varying curvature, noisy measurements, delayed/lost packets, transitions under CTRV, general robust tracking or hardware sim-to-real performance. The physical parameters remain illustrative.

All comparisons keep the same rear-view ellipsoid-area target. Whole-box FOV loss remains zero in all nine records. Causal area RMS improves rear0.0452→0.0208 and left0.3986→0.1922 but worsens right0.0357→0.2100. The previous right-view bearing error happened to bring apparent area closer to the common rear target. A side shot need not have the same apparent area as rear; area is not renormalized per mode, and the existing fixed objective has no new image-area weight. Better bearing does not imply improvement in every camera metric.

All six new records have positive sampled actual hard-state margins: global minima altitude4.33816m, speed8.37313m/s, roll/pitch12.13380° and center depth12.00817m. The corrected trajectories use more tilt during startup than CV, with a smaller positive margin. Hard actuator bounds hold and no contacts occur. Physical margins use fresh2ms MuJoCo replay, whereas FOV/area use100ms saved camera states. These checks are finite sampled evidence, not a continuous safety guarantee. Vehicle-center depth between control samples uses the existing linear interpolation of saved car positions.

Solver timings are desktop walltime under the recorded execution conditions, including parallel-run contention. The100ms exceedance statistic refers to the nominal control interval. It excludes wrapper overhead and does not establish real-time scheduling; zero prescribed simulation latency is an offline experimental condition.

## Validation and reproduction

The preflight verifies that the copied execution function differs only by forecast-channel injection, all three current-CV short regressions produce bitwise-identical original/new trajectory arrays, initial zero-rate behavior and heading wrap acrossπ are correct, and future observations cannot alter an already submitted forecast. Independent audit reconstructs CTRV from current/previous observations, checks all forecast/ref timestamps and position/velocity/heading consistency, applied controls, slew memory, warm shifts, full residual gates, dynamics, camera geometry and fresh2ms physical replay. A deliberately corrupted reference is detected. The full test suite passes314 tests; all six records pass58,446 independent checks over1,080 control intervals/54,000 physics steps.

[Validation](../results/turning-diagnosis-20261208/validation.json), [audit](../results/turning-diagnosis-20261208/audit.json), [frozen protocol](../results/turning-diagnosis-20261208/protocol.json), source snapshots and analysis snapshots accompany all accepted trajectories and diagnostics. Source hashes and the three reused CV raw-data archives are checked before and after execution. Old numerical/default files and old results are not edited.

From the `final_project` repository, reproduce into a **new** archive rather than overwrite this one:

```bash
.venv/bin/python scripts/run_turning_diagnosis.py --output results/turning-diagnosis-repeat --prepare
```

For each `SHOT` in `rear`, `left`, `right`, run the oracle command, then audit all three:

```bash
.venv/bin/python scripts/run_turning_diagnosis.py --output results/turning-diagnosis-repeat --mode oracle --shot SHOT
.venv/bin/python tools/audit_turning_diagnosis.py results/turning-diagnosis-repeat --mode oracle
.venv/bin/python scripts/run_turning_diagnosis.py --output results/turning-diagnosis-repeat --mode causal_ctrv --shot rear
.venv/bin/python tools/audit_turning_diagnosis.py results/turning-diagnosis-repeat --mode causal_ctrv --shot rear
```

Only after the built-in rear gate passes, run causal `left` and `right` with the same command and then:

```bash
.venv/bin/python tools/audit_turning_diagnosis.py results/turning-diagnosis-repeat
.venv/bin/python scripts/summarize_turning_diagnosis.py results/turning-diagnosis-repeat
.venv/bin/python -m pytest -q
```

The bounded six-condition follow-up adds no solver patch, tuning sweep or new physical mechanism. Paper, Slides, viewer and site publication remain outside this numerical task.
