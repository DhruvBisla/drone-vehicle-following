# Schedule-consistent control: final course experiment

## Result and recommendation

All eight prospectively frozen input-blocking conditions complete18s: B/C × current/delayed CV ×200/300ms. The unchanged unblocked B/C comparison completed6/8 of these positive-delay conditions. The new runs pass51,360 independent audit checks and the294-test suite. Completion improves, but blocking is not uniformly better across framing, area, tracking and actual state margins.

Use **B with application-relative blocking as the offline research candidate for the tested prescribed200/300ms schedules**, with the tradeoffs below. Keep the unblocked reference and default controller available. C uses fresh zero-latency feedback at the same update cadence; it is a causal comparator, not an implementation that solves real computation latency. At100ms, block size1 changes neither graph nor behavior. Do not claim a globally preferred controller or a safe deployment policy.

The bounded course experiment is now frozen. No further solver patches, margin tuning, disturbances, model families or physical-parameter changes are part of this result. Future work remains necessary for runtime, robust/interstage state constraints and physical identification; it is outside this course experiment. These results concern predictor-to-MuJoCo and execution-timing consistency, not hardware-validated sim-to-real.

## Why this intervention

The [previous alignment study](application-time-alignment.md) found A2/8, B7/8, C7/8 and D0/4 complete conditions, with zeros shared between B/C. B propagated accurate current13-state feedback through the committed waiting input and aligned the target forecast to application time. D shifted only warm starts and did not reproduce B's improvement.

The remaining input schedule was inconsistent: at300ms a new action was held for three100ms stages, while the NLP assumed it could change after each stage. B's300ms application-state attitude error was only0.084°/0.062° RMS for current/delayed CV, but its first executed block endpoint differed from the original NLP plan by9.49°/7.60° RMS. A same-input held rollout differed from MuJoCo by only0.108°/0.088°. This made input schedule consistency a specific testable intervention; it did not identify the sole cause of all failures.

## One explicit formulation change

Let k denote the100ms prediction stage relative to application time and d=2 or3 the physical update period in stages. The opt-in controller adds

$$u_k=u_{d\lfloor k/d\rfloor},\qquad k=0,\ldots,19.$$

All four command channels are blocked: three world-frame commanded accelerations and yaw rate. For d=3, blocks are0–2,3–5,...,15–17,18–19; the last block is truncated. For d=2, all ten blocks have two stages. B and C use the same blocking relative to their application-time plan origins.

This **adds equality constraints and reduces the admissible input-sequence set**. Physical state/input bounds,100ms stage and terminal costs, weights, model, communication and MuJoCo parameters are unchanged. It is incorrect to say that all optimization constraints are unchanged. The original control variables and100ms dynamics remain; there is no altered horizon time, weight rescaling or new fallback.

`ScheduleMPCController` is a separate opt-in subclass. The original `tracking_mpc.py` and `run_application_alignment.py` remain byte-identical to the prior frozen study. The subclass adds equalities to the parent's Opti graph; the parent's existing acceptance check evaluates the complete graph, including the new equalities. Tests deliberately violate a new equality and confirm rejection. Default block size1 adds no constraints and reproduces original graphs and short closed-loop arrays bitwise.

The exact frozen timing runner is reused with an injected controller. Physical-time warm-start shifts advance by d stages for all state/input/slack arrays and repeat the terminal column. For blocked inputs this preserves equalities, including the short final d=3 block; this property is tested. No warm projection or new solver tuning was introduced. Slew cost continues to reference the truly applied input. The committed waiting segment, omega and persistent yaw-reference propagation, frozen-message causality, initial hover, rejection handling and2ms replay remain unchanged.

The [prospective protocol](../results/schedule-blocking-20261208/protocol.json) lists all eight cases before execution. Four300ms cases were run first, then four200ms cases. No settings changed in response to results. New source hashes identify the subclass and runner; old baseline raw-data hashes remain unchanged.

## Matched B results

FOV and area below compare equal-duration prefixes within each pair. Tilt margins use the full observed record and may therefore have unequal exposure when the original run stopped.

| B condition | Duration, unblocked → blocked | Comparison prefix | Whole-box FOV loss | Area-error RMS | Minimum actual tilt margin |
|---|---:|---:|---:|---:|---:|
| Current200ms | 18→18s | 18s | 8.84→6.63% | 2.035→2.354 | −0.277→+0.218° |
| Delayed200ms | 18→18s | 18s | 8.84→6.63% | 2.748→2.202 | +1.158→+0.950° |
| Current300ms | 18→18s | 18s | 32.04→6.08% | 9.756→2.522 | −1.924→−0.0277° |
| Delayed300ms | 14.4→18s | 14.4s | 14.48→9.66% | 3.573→3.898 | −2.976→+0.0486° |

Thus all four B pairs improve box-FOV loss on matched durations, but current200 and delayed300 worsen area error. The latter has full blocked18s FOV loss7.73% and area RMS3.492; these full metrics must not be used to compute improvement against the original14.4s record. Soft-outer excursions remain separate from physical hard bounds: B blocked full-record maxima are0.677/0m at200ms and0.031/0.553m at300ms for current/delayed CV.

C shows why blocking is not a universal quality improvement. At current200ms, FOV loss worsens6.08→8.84%, area RMS1.877→2.121, and minimum actual tilt margin+3.506→−0.0997°. At current300ms, FOV improves21.55→8.29% while area worsens2.113→2.664 and soft-outer maximum rises1.607→2.382m. Delayed C300 completes18s instead of16.8s and improves matched-prefix FOV10.65→6.51%, but adds a small tilt violation. The [complete table](../results/schedule-blocking-20261208/comparison.md) preserves all cases.

## Actual bounds and execution consistency

Independent replay samples every2ms, including waiting intervals. All eight new runs retain positive altitude, speed and center-depth margins; actual thrust/torque limits hold and no contacts are recorded. Three runs cross the35° roll/pitch boundary:

| Condition | Maximum actual tilt | Violating samples /9,001 | First–last violating sample | Sampled span |
|---|---:|---:|---:|---:|
| B current300ms | 35.027678° | 4 | 12.300–12.306s | 6ms |
| C delayed300ms | 35.013160° | 4 | 12.300–12.306s | 6ms |
| C current200ms | 35.099692° | 31 | 13.532–13.592s | 60ms |

Sampled span is the time between first and last violating samples, not a continuous-time duration proof. No tolerance was added to the physical boundary to hide these violations. Predicted constraints passing does not establish actual interstage compliance. Phase-specific margins in the audit distinguish initial hold, executing an old action while the next solve is pending, and periods without a pending job.

All592 accepted input plans have exactly zero saved block-equality residual. The first actually executed block matches the declared held input. For B at300ms, original unblocked plan-to-actual attitude RMS9.49°/7.60° becomes0.0688°/0.0786° with blocking, matching the held-input predictor. These values are each condition's full observed records, with differing trajectories and, for delayed B, differing exposure. They demonstrate removal of the planned-versus-held input inconsistency; they do not isolate every cause of residual closed-loop error.

Solve/validation median is253–309ms across the new conditions and p95 is626–803ms, excluding wrapper propagation, logging and simulation. Desktop contention was uncontrolled. The recorded historical deadline field still means nominal100ms exceedance, not the actual200/300ms schedule's deadline miss. Physics uses prescribed reproducible latency; no real-time guarantee follows from these experiments.

## Verification, artifacts and bounded deliverable

The294-test suite covers default/size1 graph and trajectory regression, complete equality acceptance, all channels and tail blocks, warm-start preservation, corrupted evidence, timing/communication causality and prior model/constraint checks. The independent final audit passes51,360 checks over1,440 control intervals and72,000 physics steps. It checks every accepted plan's recurrence, declared initialization, physical bounds, original soft constraints, new block equalities and actual command schedule; it independently replays the hard MuJoCo plant. Both numerical-source and original-data hashes pass. Passing these checks verifies the observed failures/violations as well as improvements; it is not a safety certificate.

For a3–5-page report or5-minute presentation, use these existing artifacts; no paper, slide, viewer or website files were changed:

1. [A/B/C/D alignment figure](../results/application-alignment-20261208/comparison.pdf) and [protocol/results](application-time-alignment.md): separate application alignment from warm alignment and cadence.
2. [Final A/B/C/blocked comparison figure](../results/schedule-blocking-20261208/comparison.pdf): completion, matched-prefix framing, actual tilt/depth margins.
3. [Eight-pair result table](../results/schedule-blocking-20261208/comparison.md): include quality regressions, partial durations and runtime. The three residual-violation rows above state the physical limitation.

The course contribution is the matched study of finite-car framing, the accurate inner-loop predictor and communication/computation/execution timing. Delay compensation and move blocking are established principles; these implementations and finite experiments are not claimed as a novel general algorithm. See [literature and scope](research-direction.md).

The archive contains `protocol.json`, `source_snapshot/`, per-case raw arrays/logs, `physics-audit.npz`, `waiting-errors.npz`, `audit.json`, `comparison.json`, `validation.json`, `analysis_snapshot/` and manifests. To recheck the existing archive:

```sh
.venv/bin/python tools/audit_schedule_blocking.py results/schedule-blocking-20261208
.venv/bin/python scripts/summarize_schedule_blocking.py results/schedule-blocking-20261208
.venv/bin/python -m pytest -q
```

To run a new reproduction without overwriting any old records:

```sh
.venv/bin/python scripts/run_schedule_blocking.py --output results/schedule-blocking-reproduction --prepare
.venv/bin/python scripts/run_schedule_blocking.py --output results/schedule-blocking-reproduction --mode current_state_cv --delay 3
.venv/bin/python scripts/run_schedule_blocking.py --output results/schedule-blocking-reproduction --mode delayed_state_cv --delay 3
.venv/bin/python scripts/run_schedule_blocking.py --output results/schedule-blocking-reproduction --mode current_state_cv --delay 2
.venv/bin/python scripts/run_schedule_blocking.py --output results/schedule-blocking-reproduction --mode delayed_state_cv --delay 2
```

All values remain illustrative MuJoCo parameters. The next course task is explaining and packaging this frozen evidence, rather than adding another controller mechanism. Physical identification and hardware validation remain a longer-term direction.
