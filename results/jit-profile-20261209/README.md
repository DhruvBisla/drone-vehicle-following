# Bounded full-expansion JIT attempt — compilation interrupted

The single region derivative-preflight compilation was interrupted using a wall-clock-based administrative budget. A later attempt exposed a calendar-clock discontinuity, so the actual monotonic duration of this first attempt is unverified; it must not be called a demonstrated ten-minute compilation timeout. It generated 375,081,378 bytes of C (357.706 MiB). No usable object/shared library, derivative-equivalence result, candidate NLP solve, sentinel solve or new closed-loop result was produced. The planned 28 JIT requests and four non-JIT sentinels were not started.

This is an interrupted implementation attempt, not evidence that exact-derivative JIT is mathematically invalid, always slow, or impossible. In particular, the attempted compilation was a combined full derivative-preflight function, not a measured native IPOPT callback benchmark. There is no measured JIT warm speedup to report.

## What remains established

The preceding frozen serial profile (`../runtime-profile-20261209/`) completed 28 accepted requests. Its 24 warm software-pipeline requests had a 217.47 ms median and 380.63 ms p95; 21/24 exceeded 200 ms. Across those requests, median measured exact Hessian and Jacobian callback shares were 62.28% and 20.25% of `opti.solve`. Validation was about 0.032 ms. Factorization was not separately timed. The selected eight problems and three repeats are not a deployment tail estimate.

All prior numerical sources, controller defaults, model integration, cost/constraints, acceptance settings and saved experiments remain unchanged. No controls were executed by either profiling task.

## Attempt and interruption

- CasADi 3.8.2; Apple clang 21.0.0, arm64.
- Flags: `-O3 -fno-fast-math -ffp-contract=off`, plus CasADi's `-fPIC` compile flag. No fast-math and no FP contraction.
- A single expanded exact function combined objective, all constraints, objective gradient, constraint Jacobian, and full Lagrangian Hessian. No approximate Hessian was used.
- Intended checks: eight archived initial guesses and eight accepted solutions, matching parameters; deterministic multipliers `lambda[j] = 0.1 sin(1+j)` and objective factor 1, not archived optimum duals. The frozen tolerances are in protocol.json. These checks were not reached.
- Generated C completed at approximately 02:25:18.703 local; the compiler command was logged at 02:25:19. The guard attempted termination at 600.754 seconds from C completion. That signal and a scoped escalated signal were denied by the OS. Interrupting the original command session then stopped the compiler/preflight; the final log timestamp was 02:35:45.756, about 627.053 seconds of calendar-clock difference from C completion. This is not a verified elapsed-runtime measurement: the later shared-MX attempt showed a large discrepancy between calendar and monotonic clocks. The timing-based termination claim is withdrawn; the interruption and generated-code size remain established.
- The final temporary object disappeared, the reserved object is empty, no shared library exists, and the preflight command exited with status 1. No second compilation was started.
- System `memory_pressure -Q` reported 81% system-wide free percentage on each captured observation. This is not compiler RSS. Process-list/RSS APIs were unavailable. There is no observed OOM diagnosis.

The compiler wrapper was interrupted before its normal completion record, so `compiler-invocations.jsonl` does not exist. The actual command is preserved in preflight.log; resource events and failed stop attempt are explicitly retained. The guard's `administrative_timeout_SIGTERM` record denotes an attempted signal, not a successful termination.

## Evidence

- `protocol.json`: predeclared design, tolerances, source hashes and options.
- `benchmark_set_jit.py`: frozen independent harness, unchanged after prepare.
- `preflight.log`: exact compiler command, interruption and CasADi exception.
- `build/derivatives-region/exact_callbacks5nsJpS.c`: generated C, preserved for inspection.
- `resource-limit.json`, `resource-observations.jsonl`, `resource-guard.jsonl`, `enforce-resource-limit.py`: administrative amendment and monitor.
- `interruption.json`, `validation.json`: outcome and provenance checks. Validation here means archive/source/interruption accounting, not JIT numerical validation.

Do not rerun the large compilation automatically. No flags, tolerances, solver formulation or model were relaxed in response.

## Proposed next step, pending design review

Investigate exact AD callbacks that retain shared MX function calls instead of fully unrolling the entire horizon into one scalar-expression function. Reusing a compiled inner-loop function and its exact derivatives may reduce generated-code size and startup cost; this remains an untested hypothesis. Keep the same physical equations, RK4 integration, horizon, objective/constraints, exact Lagrangian Hessian, IPOPT algorithm and acceptance gate. Begin with graph/code-size and a bounded single compile, then the same derivative-equivalence checks before any solver benchmark. This proposal has not been implemented or benchmarked here.
