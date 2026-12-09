# Research direction: accurate camera-aware MPC with computation delay

**Historical decision snapshot.** Current project direction, literature interpretation and deliverable planning are maintained in Obsidian: `2-Cal/Fall 2026/ME C231A/Final Project/Research Plan and Deliverables.md`. The proposed task-level extension is in `Following Patterns.md` in the same folder. This repository document is retained for the provenance of the completed timing studies; it is not a second live planning record. Reproduction reports and frozen numerical evidence remain in this repository.

Updated December 8, 2026. This is a working research decision, not a statement of completed validation. The user authorized continued coordination between the project and simulation chats without approval at each experimental step.

## Course-project scope and contribution

The immediate deliverable is the course's 3–5 page technical report and 5-minute presentation, not a conference submission or a complete autonomous-flight stack. Paper-quality reasoning and presentation are goals; conference-level algorithmic novelty is not assumed. Existing paper/Slides authoring remains paused until requested. This document guides experiments, not permission to publish unfinished results.

Use one coherent question: **How do inner-loop prediction and delayed command execution affect whole-vehicle framing, and which timing-aware modification improves the observed failure modes?** Keep the fixed-camera vehicle-following task central; solver diagnostics support this question rather than becoming the project itself.

Our course-level contribution is an independently implemented, reproducible study combining finite-car framing, an inner-loop-aware predictor, and controlled information/execution timing, with matched ablations separating their effects. The individual building blocks are established methods. A distinctive combination and careful evidence are meaningful course work, but do not establish a globally new algorithm. Do not claim "first", hardware sim-to-real closure, recursive feasibility, guaranteed safety, or real-time execution from the current experiments.

The next method contribution is conditional on evidence: application-time-aligned camera/reference prediction, followed by at most one schedule-consistent input intervention if the B/C/D results justify it. Describe this as an adaptation and evaluation of existing control principles. No performance advantage is promised in advance, and negative results remain part of the outcome.

### Literature alignment, checked December 8, 2026

This is a focused prior-art check, not an exhaustive novelty review. The sources below establish why broad claims of inventing perception-aware or delay-compensated MPC would be inappropriate.

| Reference and inspected scope | What is already established | Our project relationship |
|---|---|---|
| [Falanga et al., PAMPC, IROS 2018](https://rpg.ifi.uzh.ch/docs/IROS18_Falanga.pdf), introduction and formulation | Couples quadrotor motion with image-position/image-motion objectives | Foundational motivation; our finite moving car, communication model, and timing experiments are project-specific adaptations |
| [Jacquet and Franchi, RA-L 2021](https://ris.utwente.nl/ws/files/250005265/Jacquet_2020_Motor_and_perception_constrained_nm.pdf), abstract and introduction; prior formulation review linked below | Perception constraints together with motor-level actuation limits | Motivates checking the actual downstream response; our ideal collective-thrust/body-torque plant is not their motor-level controller |
| [Carlos et al., ICARCV 2020](https://publications.syscop.de/Carlos2020a.pdf), Section II-B and Eq. (2a) | Forward state prediction over communication/computation delay, then NMPC initialized at the predicted state | Direct precedent for application-time alignment; that operation itself is not our invention |
| [Dirckx et al., ASAP-MPC, 2024 preprint](https://arxiv.org/abs/2402.06263), abstract only | Asynchronous trajectory updates with a tracking feedback controller to handle variable solve times | Important prior-art boundary; our single-job command-hold simulation is not a reproduction of this framework |
| [Nägeli et al., SIGGRAPH 2017](https://ait.ethz.ch/multi-view-drone), author project abstract only | Receding-horizon drone cinematography with aesthetic framing and moving actors | Cinematographic framing is established; do not equate adding an area objective with inventing aerial framing control |

The earlier [literature/design notes](literature-and-controller-design.md) document the original nine-state candidate and source equation pointers; they are historical implementation notes, not the specification of the current 13-state model. The current model and limitations are in [inner-loop prediction](inner-loop-prediction.md) and [torque regularization](nlp-conditioning-and-saturation.md).

### Bounded finish criterion

Complete the already frozen A/B/C/D experiment and its independent audit. If it identifies a specific command-hold mismatch, allow one separate intervention with a small matched confirmation set. Then freeze a reproducible course-project result, including unsuccessful cases and assumptions. Do not pursue an indefinite sequence of solver settings until every condition succeeds.

The eventual report should be able to convey the evidence in approximately three figures: (1) the control/data-flow and actual camera framing, (2) a matched framing/model ablation, and (3) delay versus coverage and realized visibility/constraint margins. The full diagnostic archive remains supporting material. These are planned figure roles, not permission to edit the paper or Slides now.

Hardware identification, a full flight stack, learned models, wind/aerodynamic extensions, and large-scale robustness certification are future work unless the user deliberately expands the scope. Accuracy remains important within this scope: keep the richer predictor and unchanged hard-limited plant while fixing the targeted numerical/timing issues.

### Completed final intervention: match predicted input holds

The [completed application-alignment comparison](../results/application-alignment-20261208/comparison.md) reports A 2/8, B 7/8, C 7/8, and D 0/4 completed conditions (B/C counts include shared zero-delay cases). The simulation chat reports 126,160 passed audit checks and independent replay of 2,905 control intervals. The project chat independently read the comparison table: B/current at 200/300 ms and B/delayed at 300 ms have negative actual tilt margins, so improved completion is not an actual-state safety result. B/current at 300 ms reaches 32.04% full-record whole-box FOV loss despite completing. Quality comparisons against shorter failed runs must use matched durations.

Its current-CV B/300 ms diagnostic finds a small application-state error, yet substantially larger attitude error between the independently varying NLP input plan and the plant holding the first command. The held-input prediction tracks that plant much more closely. These observations motivated testing schedule consistency; they do not prove it is the unique failure mechanism.

The one final course-project intervention imposes equal inputs within successive application-relative blocks of length d at 100 ms prediction resolution. Both B and C receive the same blocking rule; the N=20 terminal block is truncated explicitly. Per-stage costs, actual actuator bounds and the physical plant are retained. Blocking intentionally adds equalities; it does not leave the entire optimization feasible set unchanged.

The prespecified confirmation set was B/C × current/delayed CV × 200/300 ms (eight runs), with four 300 ms cases first and four 200 ms cases checking whether existing gains were lost. Default/d=1 regression was checked separately. The [final comparison](../results/schedule-blocking-20261208/comparison.md) reports 8/8 complete; the project chat read the audit record confirming 51,360 checks, zero reported errors, and 1,440 executed control intervals. The simulation chat reports physics replay of 72,000 substeps and 294 passed tests. These verification counts assess numerical/data consistency, not physical safety.

The course conclusion is conditional: **application-time alignment plus schedule-consistent inputs is a supported offline candidate for the tested 200/300 ms delayed conditions**. For current-state CV at 300 ms, whole-box FOV loss falls from 32.04% to 6.08% over equal 18 s records. For delayed CV at 300 ms, the run extends from 14.4 s to 18 s; over the common 14.4 s prefix FOV loss falls from 14.48% to 9.66%, while area RMS worsens from 3.573 to 3.898. B/current at 300 ms still exceeds the actual tilt bound by about 0.02768 degrees. C/current at 200 ms is an explicit counterexample to universal improvement: FOV loss rises from 6.08% to 8.84%, area error increases, and an actual tilt violation appears. C is an ideal timing comparator, not an implementable zero-latency solution to positive computation delay.

Freeze numerical experiments at this point. Do not add controller mechanisms to erase residual violations or cherry-pick a universal winner. Keep opt-in configurations, originals and failed runs. Final deliverable work can explain the mechanism, evidence and limits; it must distinguish prescribed latency from achieved runtime and retain unresolved actual-state margins and framing/area tradeoffs.

## Main question

Can an accurate inner-loop prediction model support reliable camera-aware vehicle following when commands arrive late, while retaining the simulated actuator limits and measuring actual constraint violations?

Keep the bounded-smoothed 13-state predictor as the research starting point. Keep the hard-predictor version as an ablation and the older nine-state lag predictor as a regression/reference. A higher completion count alone does not justify ignoring a measured prediction error. Conversely, adding physical detail is useful only when its accuracy, numerical behavior, and effect on closed-loop performance are evaluated separately.

The immediate study concerns **predictor-to-MuJoCo agreement and delayed control**. Physical mass/inertia/gains remain illustrative. Hardware sim-to-real validation requires sourced or identified parameters and experimental data; no current numerical result substitutes for those.

## Evidence motivating the next experiment

- [Torque regularization](nlp-conditioning-and-saturation.md) improved known-condition completion from 13/18 to 18/18. The hard-clipped physical plant was unchanged. Independent command tests measured the small extra prediction error.
- [Prospective routes and latency](generalization-and-delay.md) found 22/22 completed prospective conditions, but the two new routes are milder than the original team route.
- In the prescribed-latency study, only the two zero-latency conditions completed. All six 100–300 ms conditions stopped, and one had actual attitude and camera-depth violations before stopping. Audits establish consistency of those negative results, not controller success.

These observations motivate a timing-aware intervention rather than additional model-detail changes or arbitrary weight tuning.

## Next controlled comparison

Freeze the existing physical plant, bounded torque smoothing, controller costs and bounds, car trajectories, communication histories, and old result archives. Use the team route and region objective first, with current-CV and delayed-CV information. The 0/100/200/300 ms latency cases remain the development conditions; they are no longer held-out data.

| Arm | Observation and plan origin | Command schedule | Purpose |
|---|---|---|---|
| A: uncompensated | Submission-time state and target prediction | Old command held until a single pending job returns | Preserve the existing negative reference |
| B: application-time alignment | Predict the current state forward under the committed old input, and align the car prediction to the same future application time | Same prescribed delay and update times as A | Test compensation for stale state and reference |
| C: matched cadence | Fresh feedback at application time, with zero computation latency | Same first application time, initial hold, and subsequent update times as A/B | Separate information staleness from reduced update frequency; this is an ideal diagnostic |
| D: aligned warm start only | Submission-time state and target prediction, as in A | Same delay and holds as A; warm starts shifted by elapsed plan time | Isolate the warm-start intervention at 200/300 ms |

The reviewed execution plan contains 18 new runs: two shared zero-delay regressions, six positive-delay B cases, six positive-delay C cases, and four D cases (200/300 ms, both information modes). Reuse the eight original A records with verified source/protocol compatibility. B is explicitly a delay-aware package including elapsed-time warm alignment; compare B against D to better isolate application-time alignment and D against A to isolate warm-start shifting. At 100 ms the existing one-stage warm shift already matches elapsed plan time.

Share identical zero-delay cases only when array-level equivalence is established. B/C/D retain the original optimization cadence assumptions inside their horizons; schedule-consistent move blocking is not part of this first intervention.

### Timing and causality requirements

1. At submission time, freeze the available feedback and delivered vehicle messages. Predictor calls must not read future plant states or messages delivered while the job is pending.
2. Propagate position, velocity, attitude, body angular velocity, and persistent yaw reference under the actual committed input. Timestamp the target prediction from the same application instant. A projected state is an estimate, not a future measurement.
3. Keep the previously applied input for the input-change cost. Distinguish optimized, pending, accepted, applied, and rejected commands in the log.
4. Check the committed waiting segment independently. Constraints imposed only after application cannot establish safety while a command is pending.
5. Keep the original physical integration and check actual state margins at its 2 ms resolution. Preserve the original vehicle trajectory; interpolate it explicitly for between-sample geometry checks rather than regenerating a different path.
6. Under the single-job schedule, 200/300 ms delays also cause longer input holds. An NLP that permits a different command every 100 ms still has a schedule mismatch. First identify this as a remaining limitation of alignment-only B; test schedule-consistent move blocking as a separate intervention if needed, with the corresponding cadence control treated consistently.
7. Align warm starts by plan timestamps and elapsed physical time. Record how tails are filled. Do not silently change the historical reference's one-stage-shift policy.

### Evaluation and acceptance

Prespecify the matrix before interpreting its results. Retain every failed or interrupted run with a reason and its physical coverage. Report completion separately from whole-car visibility, image-area error, following error, control variation, soft-region excursion, and actual physical-state violations. Compare quality over common physical durations when either run stops; also report each run's full observed coverage.

Measure application-state prediction error against the later hard-plant state, separately from tracking error. Audit event order, observation age, applied controls, and fresh physical reintegration. Zero-delay regression checks must retain the previous accepted behavior unless an explicitly named intervention changes it.

Prescribed delays provide reproducible experiments. They do not establish that the solver meets those deadlines. Desktop wall time is separately reported; continuous-time physics during a prescribed delay does not itself demonstrate real-time execution.

## Decisions after the timing study

- If B improves over A and approaches C, test additional communication seeds and a small prespecified variable-delay set with the candidate frozen.
- If C also fails, investigate longer command holds and the resulting reachable motion, rather than attributing everything to stale feedback. Evaluate schedule-consistent optimization separately.
- If B fails despite accurate application-state prediction, inspect the frozen NLP and rejected iterates. Do not loosen physical limits to manufacture completion.
- If actual state violations persist despite accepted predictions, characterize error and investigate explicit margins as a distinct experiment. Empirical margins are not a recursive-feasibility or safety proof.
- Profile solver execution and derivative evaluation before choosing runtime changes. Revalidate numerical and closed-loop behavior after changes; mean runtime alone is not sufficient to assess deadlines.
- Develop a deadline/failure policy only after specifying its intended operating conditions and evaluating it independently. Stopping a numerical record is not a deployable fallback controller.

Sourced vehicle parameters, motor response, sensor/communication uncertainty, and eventually hardware identification follow as separate physical-model variants. Preserve the current illustrative plant so that their effects can be measured. Visual asset replacement is independent of physical calibration.

## Coordination and reporting

The simulation chat owns numerical source/configuration changes, experimental archives, numerical reports, and its existing progress notes. The project chat reviews the protocol, explains results, and maintains this direction document; it does not edit numerical files concurrently. Continue exchanging implementation concerns and results without waiting for per-round user confirmation.

Keep paper, Slides, viewer, and public-site changes separate from research runs. Promote only reviewed evidence to those artifacts. Report meaningful successes, failures, and changes in direction; do not present unfinished runs as completed results.
