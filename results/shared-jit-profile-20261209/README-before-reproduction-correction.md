# Shared-MX exact-derivative frozen-problem benchmark

All 28 JIT requests and four non-JIT sentinels were accepted by the original gate. No control was executed. The 24 warm JIT requests have adjusted software-pipeline median 98.846 ms, p95 168.607 ms; 0/24 exceed 200 ms. These are eight selected problems repeated three times, not deployment tail probabilities.

## Paired frozen problems

| Case | Submit [s] | Original median [ms] | JIT median [ms] | Ratio | Original / JIT iterations | JIT p95 [ms] |
|---|---:|---:|---:|---:|---|---:|
| smooth_lane_change/region | 4 | 208.389 | 96.018 | 2.17 | [15, 15, 15] / [15, 15, 15] | 99.486 |
| smooth_lane_change/region | 14 | 208.060 | 94.865 | 2.19 | [15, 15, 15] / [15, 15, 15] | 94.883 |
| smooth_lane_change/region_area | 4 | 222.216 | 99.436 | 2.23 | [15, 15, 15] / [15, 15, 15] | 101.155 |
| smooth_lane_change/region_area | 14 | 216.316 | 99.686 | 2.17 | [15, 15, 15] / [15, 15, 15] | 99.752 |
| speed_weave/region | 4 | 196.403 | 90.725 | 2.16 | [14, 14, 14] / [14, 14, 14] | 90.732 |
| speed_weave/region | 14 | 381.102 | 168.628 | 2.26 | [28, 28, 28] / [28, 28, 28] | 170.152 |
| speed_weave/region_area | 4 | 218.621 | 97.320 | 2.25 | [15, 15, 15] / [15, 15, 15] | 98.423 |
| speed_weave/region_area | 14 | 332.465 | 147.050 | 2.26 | [24, 24, 24] / [24, 24, 24] | 147.173 |

Pipeline includes current packet prediction, feedback assembly, committed-input propagation/cropping, physical-time warm shift, controller setup/solve/validation and held-input restoration. Only measured solver-entry capture is subtracted; other instrumentation overhead remains. It excludes backend setup, file/log I/O, channel-history reconstruction, hardware transport and physics simulation. Raw timings remain in candidate/results.json.

## Equivalence and solution checks

Identical symbolic objective/constraints, exact Hessian, 13-state dynamics, integration, horizon, all weights/bounds, IPOPT algorithm/options and acceptance tolerance are retained. Only derivative representation/execution changes: graph generation preserves shared MX calls, while the candidate retains the original expanded f/g and injects compiled exact gradient/Jacobian/Lagrangian-Hessian callbacks. IPOPT reads these as External functions; those actual callbacks are the ones validated. All x0, p and initial dual arrays match the original profile bitwise for every request; each repetition resets archive memory independently.

Uncompiled/compiled f, g, gradient, Jacobian and full Lagrangian Hessian pass the predeclared absolute-plus-relative tolerances at eight x0 and eight archived accepted solutions. Shapes, sparsity and finite values match. Diagnostic multipliers are lambda[j]=0.1 sin(1+j), objective factor=1; they are not archived optimal multipliers. See derivative-preflight.json for all errors.

Every returned solution is independently evaluated against the original uncompiled objective and full constraint graph. Full solution/action/slack/objective differences are retained in summary.json, with physical-state prediction differences. Numerical equivalence at these points does not establish closed-loop equivalence or a safety guarantee.

## Construction, compilation and first use

| Case | Controller constructor [ms] | Configuration-probe construction using library [ms] | First optimizer pipeline [ms] |
|---|---:|---:|---:|
| smooth_lane_change/region | 189.969 | 295.580 | 387.642 |
| smooth_lane_change/region_area | 210.712 | 299.158 | 405.215 |
| speed_weave/region | 193.165 | 300.117 | 383.464 |
| speed_weave/region_area | 213.514 | 302.540 | 399.036 |

Opti.to_function constructs an unused solver closure without invoking it. It is a configuration/External-binding probe, not prewarming the subsequent original Opti.solve instance; that first call still includes lazy setup. The probe timing is separate overhead and is not a clean cold-start comparison with the earlier profile. Successful compiler invocations and durations are in compiler-invocations.jsonl (region530.067s,area931.967s). Earlier interrupted attempts,calendar-clock correction,API-binding correction,size-gate exception and user cancellation of time/size caps are separately preserved. The uncapped area log inherits an obsolete600s label; its controlling wrapper and monotonic metadata have no fixed deadline. Only the final successful builds are listed as usable libraries; generated C/library files are retained under build/. All fresh controllers reuse the same prevalidated library for that objective. Library compilation is separate from the table below and is not included in backend or warm timings. There is no compiler cache during the successful builds, but library loading reuses artifacts and OS caches; desktop load is uncontrolled. First use is the first optimizer call after backend construction, a different startup timing decomposition from the earlier profile.

## Contemporary non-JIT sentinels

Four t14 non-JIT requests use archived warm initial guesses but fresh solver instances. Their first-call pipeline includes lazy setup despite the earlier unused to_function probe, so their walltime is NOT a warm comparator and is not used in speedup ratios. Callback timings and exact solutions are retained as limited contemporary checks. They do not replace the reference. All run after JIT; drift/thermal/order effects are not randomized.

| Case | Earlier reference median [ms] | Sentinel first-call pipeline [ms] | Iterations |
|---|---:|---:|---:|
| smooth_lane_change/region | 208.060 | 3046.298 | 15 |
| smooth_lane_change/region_area | 216.316 | 3000.470 | 15 |
| speed_weave/region | 381.102 | 3467.447 | 28 |
| speed_weave/region_area | 332.465 | 3247.272 | 24 |

## Reproduction

Frozen protocol and exact source hashes: protocol.json. Full entry/solution/stats: candidate/trial-* and sentinel/trial-*. derivative-preflight.json records numerical checks. validation.json records source/artifact checks. No original numerical source, default configuration, archive or closed-loop trajectory is modified.

```sh
.venv/bin/python tools/benchmark_shared_jit.py --output results/shared-jit-reproduction --phase prepare
.venv/bin/python tools/benchmark_shared_jit.py --output results/shared-jit-reproduction --phase graph --mode region
# Use documented guarded/binding adapters below;originalhess_l option was rejected before solves
# After reviewing region, repeat graph/compile-check with --mode region_area
.venv/bin/python tools/shared_jit_backend.py --output results/shared-jit-reproduction --phase benchmark
.venv/bin/python tools/summarize_shared_jit.py --output results/shared-jit-reproduction
```
