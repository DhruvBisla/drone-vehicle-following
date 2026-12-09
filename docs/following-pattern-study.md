# Rear and rear-quarter filming: bounded task study

## Outcome

All 10 frozen conditions complete 18 seconds with zero sampled whole-car FOV loss. Straight-line rear and ±30° rear-quarter tracking remain essentially at their requested nominal geometry. On the constant-radius turn, however, steady viewpoint error persists at approximately +12–13°. Keeping the car visible is therefore not equivalent to delivering the requested shot.

A six-second quintic shot change reduces acceleration/yaw-command changes and peak actual tilt relative to the finite-feedforward pose step in both routes. It does not remove the turning viewpoint bias, and it does not improve every tracking statistic. These are results for one fixed current-CV/zero-computation-delay setup, not general filmmaking capability or hardware validation. The earlier numerical/timing archives remain unchanged.

## Task and implementation

The car-center frame has +x forward, +y left and +z upward. The requested offset is

$$r(\beta)=[-\rho\cos\beta,\ \rho\sin\beta,\ h]^\top,$$

with horizontal range $\rho=12$ m and height above the car center $h=12\tan25^\circ=5.595692$ m. Rear, left rear-quarter and right rear-quarter use $\beta=0,+30,-30^\circ$. Ground car position is converted to center position by adding 0.75 m. The fixed camera remains 25° downward with a 70°×45° FOV and a 4×1.8×1.5 m car box.

The world reference and its velocity are

$$p_r=\hat p_{c,\mathrm{center}}+R_z(\hat\psi_c)r(\beta),\qquad
v_r=\hat v_c+R_z(\hat\psi_c)\bigl(\dot{\hat\psi}_c J r+r_\beta\dot\beta\bigr),$$

where $J[x,y,z]^\top=[-y,x,0]^\top$. Vehicle derivatives come only from the supplied prediction sequence. Here current-CV holds its supplied heading constant, so predicted heading rate is zero; true future turning rate is not supplied to MPC. The operator's shot schedule is separately known over the full 2-second horizon, using each forecast state's absolute timestamp. Nominal look-at yaw is $\hat\psi_c-\beta$, used only for the initial level pose. No car-heading-equals-drone-yaw cost or per-step attitude overwrite is added.

The opt-in `PatternMPCController` uses the existing **fixed-reference** objective, accurate 13-state bounded-smoothed predictor, whole-box soft visibility constraints and soft outer region. Position/velocity reference parameters are substituted into the original objective. The original constraints, physical bounds, all weights, actual plant, torque clipping, camera and source files remain unchanged. In particular, the old preferred-region penalty is not active: it would oppose lateral ±6 m requests. The outer region and its penalty remain active. Image-area cost stays zero, as in the original fixed family; area is independently evaluated against the same original rear-view target in every mode.

`pattern=None` follows the original controller exactly. At fixed X/U, the original and substituted objective agree when given identical references, and all constraint values agree. Current-CV beta-zero reference position difference is zero and velocity difference is at most 7.11e−14 m/s across 12 tested forecasts. The analytic derivative is not claimed equivalent to the old finite-difference derivative for arbitrary turning forecasts. A three-step nominal-rear closed-loop regression gives state difference 1.78e−16 and command difference 7.26e−16; the disabled extension is bitwise identical. Cold retry reuses the same timestamp/reference; subsequent solves update it without a stale parameter cache.

## Frozen ten-case protocol

[protocol.json](../results/following-patterns-20261208/protocol.json) defines three steady shots on straight and constant-radius-turn routes (six runs), plus step versus quintic rear-to-left transitions on those same routes (four runs). Every run uses current-state CV, zero prescribed computation latency, 100 ms control stages, horizon 20, and 18 seconds of requested duration. No new communication/delay sweep, physical-model change, weight tuning or solver patch is introduced.

Steady cases start at their own nominal shot position, level look-at yaw, current car translational velocity, zero body angular velocity, initial-yaw persistent reference, and hover as the previous applied input. Thus they test steady-mode maintenance with startup, not recovery from a common rear position. Turning initialization is physically valid but is not a perfect turning equilibrium. Transition pairs share exactly the same rear initialization.

Both transitions begin at t=6 s. The step changes requested position immediately while using finite transport feedforward ($\dot\beta=0$ on either side); no numerical differentiation across the position jump injects an artificial velocity impulse. The smooth request uses $10s^3-15s^4+6s^5$, with $s=(t-6)/6$ clipped to [0,1], finishing at t=12 s. It uses analytic bearing velocity and acceleration. Neither condition is an unknown command response: the step can trigger anticipatory motion during the t=4–6 s preview interval.

Before running, separate analytic-true-route design checks and causal-CV reference checks were saved. The smooth relative speed/acceleration maxima are 1.963495 m/s and 1.009706 m/s². Straight world-reference speed/acceleration maxima are 4.944607 m/s and 1.009706 m/s²; the turning values are 4.807402 m/s and 1.911981 m/s². Ideal force/tilt demands remain within the frozen command limits. These are kinematic checks, not closed-loop feasibility proofs. The step's discontinuous position request is not a physically realizable instantaneous translation even though its feedforward stays finite.

## Viewpoint tracking and framing

Actual bearing is $\beta_{\mathrm{actual}}=\operatorname{atan2}(r_y,-r_x)$, calculated from the saved actual car-center frame. Wrapped error is evaluated against the request at the same physical time. Ground truth is used for scoring, not future control prediction. The post window is t=12–18 s, separated from startup and transition.

| Steady shot | Straight post bearing/position error | Turning post bearing RMS | Turning post position RMS |
|---|---:|---:|---:|
| Rear | Approximately zero | 12.356° | 2.578 m |
| Left +30° | Approximately zero | 12.604° | 2.625 m |
| Right −30° | Approximately zero | 12.857° | 2.755 m |

The turning signed bearings settle near +12.36°, +42.60° and −17.14° respectively, so all three modes have a positive bias in this left-turning route. No left/right mirror symmetry is expected for a fixed turning direction. The common sign and persistence are consistent with limitations of the current-CV forecast and the fixed objective/closed-loop tradeoff; this experiment does not isolate a unique cause.

All 10 sampled whole-car FOV losses are zero. This is a comparatively generous geometry: the minimum actual corner margin stays positive. The common physical ellipsoid-area reference is 0.0174932166 in normalized projection units, not a detector bbox or measured silhouette. Straight rear-quarter area error is about 0.17757 relative to that same target, even with essentially exact position tracking. Equal range does not imply equal apparent size. Turning full-record area RMS is 0.045/rear, 0.399/left and 0.036/right; the smaller right-shot area error does not mean it follows the requested bearing more accurately.

![Requested and actual bearing](../results/following-patterns-20261208/bearing.png)

## Step versus smooth change

These metrics use the common t=6–12 s transition interval. Command-change rates are differences in successive **commanded** acceleration/yaw-rate divided by 100 ms; they are not measurements of physical jerk.

| Route | Acceleration-command change RMS, step→smooth | Yaw-command change RMS, step→smooth | Whole-record peak actual roll/pitch, step→smooth |
|---|---:|---:|---:|
| Straight | 1.701→0.615 m/s³ | 0.191→0.076 rad/s² | 18.289→5.385° |
| Turning | 1.884→0.717 m/s³ | 0.223→0.077 rad/s² | 23.399→10.230° |

Preview-period command changes also decrease: acceleration-command-change RMS is 4.689→0.259 m/s³ on straight and 4.869→0.391 m/s³ on turning. These observations support reduced command variation and smaller peak tilt for the chosen smooth schedule. The schedules have different targets during t=6–12 s, so their bearing-error RMS alone is not a fair measure of motion smoothness.

Keep the counterexamples: straight post bearing RMS is approximately 0.0004° for step versus 0.0511° for smooth, reflecting their different arrival times; both are small. Turning transition bearing RMS is 11.851° for step versus 12.382° for smooth. Their turning post errors remain approximately 12.60°/12.61°. Smoothing the request does not fix persistent turning viewpoint error. Both conditions already retain the entire car in frame.

[The full table](../results/following-patterns-20261208/comparison.md) and [machine-readable comparison](../results/following-patterns-20261208/comparison.json) retain full/startup/preview/transition/post exposure, bearing and position error, common-target area error, command changes and physical margins. No runs are omitted.

![Actual paths and rigid-camera metrics](../results/following-patterns-20261208/framing.png)

## Verification and limits

305 tests pass. All 127,490 independent audit checks pass over 1,800 control intervals and 90,000 physics steps. The audit independently reconstructs requested bearings and full reference velocity, checks absolute timestamps/current-CV information, validates accepted plan dynamics and constraints, and replays every actual input through fresh hard-clipped MuJoCo physics. Source/previous-archive hashes are checked before and after execution. Passing an audit verifies evidence integrity; it does not turn a 12° shot error into success.

All actual 2 ms altitude, speed, roll/pitch and center-depth margins are positive. Across the matrix, the smallest margins are 4.297860 m altitude, 8.855337 m/s speed, 11.600939° tilt and 11.743537 m center depth. Actual thrust/torque limits hold and no contacts are recorded. Whole-box camera metrics are sampled at 100 ms; the physical-bound replay is 2 ms. Neither sampling rate supplies a continuous-time safety proof. The preset zero computation delay does not establish real-time execution, and the illustrative plant remains uncalibrated to hardware.

The bounded conclusion is that the existing camera-aware MPC can maintain these nominal straight shots and execute a smoother requested transition under the chosen setup, while turning exposes a persistent task-level viewpoint error despite visibility. No new forecast family, weight tuning, solver mechanism or physical parameter is added to conceal that result. The canonical research plan remains in the project's Obsidian `Following Patterns.md` and `Research Plan and Deliverables.md`; this file is a technical evidence record.

## Reproduction and artifacts

The archive [README](../results/following-patterns-20261208/README.md) links the protocol, validation, regression and audit. `source_snapshot/` contains numerical sources; `analysis_snapshot/` and its manifest preserve analysis/tests/report. Each case includes raw trajectories, decisions, communication and a 2 ms replay. Figures use saved actual states and quaternion-based camera projections, not a desired-path animation. No demo, paper, Slides or website has been published or updated by this phase.

```sh
.venv/bin/python tools/audit_pattern_study.py results/following-patterns-20261208
.venv/bin/python scripts/summarize_pattern_study.py results/following-patterns-20261208
```

To repeat without overwriting the frozen records:

```sh
.venv/bin/python scripts/run_pattern_study.py --output results/pattern-reproduction --prepare
.venv/bin/python scripts/run_pattern_study.py --output results/pattern-reproduction --route straight
.venv/bin/python scripts/run_pattern_study.py --output results/pattern-reproduction --route constant_radius_turn
```
