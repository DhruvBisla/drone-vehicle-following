# Application-time alignment under computation delay

## Finding and course-project scope

With the frozen 13-state bounded-smoothed predictor and unchanged hard-clipped MuJoCo plant, application-time alignment improves completion from A's 2/8 to B's 7/8 conditions. C (fresh feedback, zero computation latency at the same application cadence) also completes 7/8. Warm-alignment-only D completes 0/4 positive-delay conditions. These are finite development conditions, not independent statistical replications or a hardware/real-time result.

Completion alone is insufficient: B at current-state200/300ms and delayed-state300ms crosses the actual35° roll/pitch bound. Both B and C fail to complete delayed-state300ms. The remaining difference between the planned100ms input sequence and the actually held200/300ms input is measurable. One final schedule-consistent move-blocking ablation is justified; after that ablation, freeze the course result, including negative results. The course contribution is a matched framing/model/timing study, not a claim that ordinary delay compensation or move blocking is a new algorithm. See [research direction](research-direction.md).

## Frozen protocol

[Prospective protocol](../results/application-alignment-20261208/protocol.json) fixes18 new runs: two shared zero-delay regressions, six B, six C, four D. A's eight original records remain byte-identical. Both information modes use the team route and seed7. Horizon20,100ms stages,18s duration,2ms physics, weights, physical bounds, soft outer-region treatment, communication, actual actuator clipping and predictor parameters are unchanged.

For schedule d=1,2,3, applications occur at d,2d,... strictly before180. Before the first application, the input is hover. B/D submit d stages before each application. C solves with fresh feedback at the same application times with zero prescribed computation latency. A failed job stops the record when its result becomes available; its input is never applied. The physical plant advances throughout the wait. The desktop solve wall time does not determine simulated delay.

- **A:** submission-time state/target, legacy one-stage warm shift; archived baseline.
- **B:** propagate the full13-state feedback under the committed old input to the application time; propagate the frozen vehicle prediction to the same time. Physically aligned warm starts are also enabled, so B is a delay-aware package.
- **C:** fresh state/received message at the matched application time; physically aligned warm start. It controls for update cadence and initial hold.
- **D:** submission-time state/target, physically aligned warm start only. B-D isolates application alignment (both drone and target time); D-A isolates warm alignment.

No future true state or pending-period packet enters a submitted solve. Channel horizon increases to N+d, and independent regeneration verifies identical packet timestamp/age/drop/delivery histories to the original N channel. The slew reference remains the genuinely applied input, including on failure through a `finally` restore. The full omega and persistent yaw-reference memory are propagated.

Each new plan records its absolute origin. For a q-stage advance, the wrapper shifts every stored state/input/slack array q−1 stages before the existing solver's one-stage shift; tails repeat the final column. The first solve has no prior guess. A cold retry clears guesses without a second external shift.

No move blocking is present in this archive: the NLP still allows future inputs to change every100ms. Waiting-segment predictions are sampled every20ms for diagnostics; they are not additional enforced constraints. Actual margins are independently checked every2ms over the entire physical record.

## Results

| Information | Schedule | A duration | B duration | C duration | D duration |
|---|---:|---:|---:|---:|---:|
| Current CV | 0ms | 18s | 18s | shared18s | — |
| Current CV | 100ms | 12.5s | 18s | 18s | — |
| Current CV | 200ms | 12.2s | 18s | 18s | 12.2s |
| Current CV | 300ms | 6.6s | 18s | 18s | 9.6s |
| Delayed CV | 0ms | 18s | 18s | shared18s | — |
| Delayed CV | 100ms | 17.2s | 18s | 18s | — |
| Delayed CV | 200ms | 16s | 18s | 18s | 12.8s |
| Delayed CV | 300ms | 6.3s | 14.4s | 16.8s | 8.7s |

All six new stopped runs retain their final rejected diagnostics. Five end with `Maximum_Iterations_Exceeded`; delayed D300 reports `Infeasible_Problem_Detected`, which is not a proof that the original physical problem has no feasible solution. D200 delayed stops earlier than A200; warm alignment does not guarantee improvement.

| B condition | Min actual tilt margin | Full-observed box outside FOV | Soft outer max |
|---|---:|---:|---:|
| Current100 | +0.619° | 7.73% | 1.211m |
| Current200 | −0.277° | 8.84% | 1.041m |
| Current300 | −1.924° | 32.04% | 5.193m |
| Delayed100 | +1.448° | 7.18% | 0.695m |
| Delayed200 | +1.158° | 8.84% | 0.052m |
| Delayed300, partial | −2.977° | 14.48% | 0m |

All new altitude/speed/center-depth margins are nonnegative. All C tilt margins are positive, despite C delayed300's solver failure. D current200/300 also crosses the tilt bound. Hard actuator limits hold and replay records no contacts. These sampled findings do not prove continuous-time safety. The outer region is soft and its departures must not be labeled physical hard-bound violations.

[Full table](../results/application-alignment-20261208/comparison.md) includes FOV, area, tracking and margins for every condition. [Machine-readable comparison](../results/application-alignment-20261208/comparison.json) includes same-duration pairwise comparisons and global common prefixes, so different-length full records are not treated as equally exposed. On the common initial6.6s/current and6.3s/delayed prefixes, B/C box-FOV loss is0 at all delays; A300 loss is20.90%/23.44%. This does not describe the late-run deterioration visible in the full records.

![Completion and actual margins](../results/application-alignment-20261208/comparison.png)

## Why alignment helps, and what remains

At submission, the vehicle keeps moving under the previous command. The optimizer needs the state and target estimate at the time its new command can actually start. B accounts for that committed motion. D keeps the old state while shifting guesses, so it cannot correct this physical time discrepancy.

At300ms, B's state prediction at application has position RMS1.69mm/current and1.44mm/delayed, attitude RMS0.084°/0.062°. Yet at the end of the first executed300ms block, the original NLP trajectory has attitude RMS9.49°/7.60° against the actual plant. Rolling out the same first input held throughout the block yields only0.108°/0.088°. This supports execution-schedule mismatch as a relevant mechanism; it does not establish it as the only cause of failure or remove stale vehicle-prediction effects.

The final intervention will constrain future inputs to be constant over application-relative d-stage blocks in both B and C. This adds input equality constraints and reduces the feasible input-sequence set. It keeps physical bounds, plant, weights and100ms cost accumulation fixed. It is an isolated ablation, not a silent correction of these records.

## Verification and limitations

- 282 tests pass, including corrupted-causal-evidence rejection, all warm/slack shifts, cold-failure memory restoration, timing and zero-delay equivalence.
- 126,160 independent checks pass across all18 new records:2,905 physical control intervals and145,250 physics steps. Both full zero records match every25 original archived array bitwise.
- Every accepted plan has its recurrence, original constraints and declared initial state checked. Frozen source and32 original baseline data hashes are unchanged. Independent MuJoCo replay checks waiting intervals as well as periods after application.
- `physics-audit.npz` preserves2ms actual13-state samples; `waiting-errors.npz` preserves independent waiting errors. Audit JSON separately classifies initial hold, old input executing while a new job is pending, and periods without a pending job. The20ms predicted waiting margins are reported separately from actual2ms margins.
- Solve/validation wall time excludes propagation/wrapper/logging overhead. The historical `solve_deadline_exceedance_fraction` measures nominal100ms exceedance, not the actual schedule's deadline miss. Prescribed finite delays do not demonstrate real-time execution.
- No weights, physical parameters, hard bounds, model family, viewer, site or paper were changed by this experiment. The mass/inertia and actuator values remain illustrative; this closes a predictor-to-MuJoCo timing gap, not an experimentally verified sim-to-real gap.

Reproduce the audit and summary with `.venv/bin/python tools/audit_application_alignment.py results/application-alignment-20261208` and `.venv/bin/python scripts/summarize_application_alignment.py results/application-alignment-20261208`. Source and analysis snapshots preserve the exact artifact versions.
