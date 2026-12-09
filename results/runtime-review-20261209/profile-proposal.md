# Runtime evidence and a bounded serial profile proposal

Status: read-only inventory completed; proposed re-solves below have not run. No controller/source/options/tolerance/weights/model/physical limits changed. This is runtime diagnosis, not another closed-loop study.

## What existing evidence establishes

All four set-delay records were executed using two concurrent route workers. Each first solve takes about 3.05–3.10 s. Excluding that first call, medians remain 216.21–224.91 ms, p95 363.06–418.13 ms, maximum 427.82–915.56 ms. There are zero cold retries in all ten core/delay records; retries cannot explain these times. These medians are not a serial-controller benchmark, and the startup peak alone does not explain the warm calls exceeding 200 ms.

The same accurate dynamics appear in the new fixed comparators, whose zero-delay warm medians are 106.45/107.25 ms under the earlier concurrent run. This is evidence against attributing all excess cost to the 13-state model alone. It does not isolate region slack structure, solver iterations, operating trajectory, or load as a unique cause.

Current graph counts, read without solving:

| Objective / blocks | Scalar variables | Scalar constraint rows | Scalar parameter entries |
|---|---:|---:|---:|
| Fixed, q1 | 533 | 1613 | 752 |
| Region or region+area, q1 | 653 | 1853 | 689 |
| Region or region+area, q2 | 653 | 1893 | 689 |

Region adds 120 preferred slack variables, 120 nonnegative rows and 120 preferred-face rows. q2 adds 40 equality rows; it still has all 80 scalar U variables. The area term changes objective nonlinearities but does not add decision variables/constraints. Graph size is established; its runtime contribution is not yet measured.

In normal successful calls, saved `solve_ms` begins immediately before `opti.solve()` and ends after extraction of X/U/slacks/constraint values, `stats()`, residual validation, and memory updates. It excludes initial parameter/guess setup, relative-reference setup, later subclass objective/residual diagnostics, car-channel prediction, waiting propagation, external warm shifting and event/log construction. If cold retry occurred, the outer wrapper instead overwrites solve_ms to include both attempts and their setup; no such case occurs in these archives. Thus `solve_ms` is neither pure IPOPT time nor full controller-pipeline latency.

`max_iter=250` is an iteration cap, not a 200 ms deadline. `expand=True` is already enabled for the inner-loop model. No current result records `iter_count`, per-iteration traces, callback counts/times or factorization time. `opti.stats()` is called but only selected fields are saved. The startup spike is compatible with first-use solver initialization/expansion plus a cold solve, but their shares are not measured.

## Minimal proposed serial protocol

Use the four frozen 200 ms cases. Select submission steps 40 and 140 (physical t=4 and 14 s) in each, fixed before profiling: eight distinct frozen NLP/initial-guess cases. These are representative scheduled points, not a statistical sample or an unbiased tail estimate. Include the archived first submission once per objective/route as a separately labeled startup trial. For the eight warm cases, run three serial repeats, restoring identical data before each solve: 24 measured warm re-solves plus four startup trials, 28 solves total. No commands are applied and no MuJoCo closed-loop matrix is run.

Each serial worker constructs the identical controller and solver once. Time constructor setup separately and use the archived first solve to expose first-use overhead; do not include that startup in warm percentiles. For every measured warm trial restore the archived immediately preceding accepted X/U/common/preferred/outer slacks, actual held action, previous/new application origins, current feedback, and submitted forecast. Apply the same external one-stage plus core one-stage shift. Never use the current case's accepted solution as its initial guess, and never let one repeated trial's solution seed another. Original code does not warm-start dual multipliers, so do not introduce them.

Rebuild the received channel history up to the previous observation outside the timed section. Time only the next current-message prediction and the actual controller pipeline: feedback assembly, same held-input propagation, forecast cropping, physical warm alignment, parameter/guess setup, unchanged solve/acceptance, and command-ready return. Exclude NPZ/file I/O, archive analysis, replay/debug-only hold-vs-plan diagnostics and plotting. Report those excluded costs separately if measured. This is a software pipeline benchmark from available feedback to command readiness, not hardware sensor-to-actuator latency.

A temporary instrumentation harness may wrap existing Python/CasADi entry points without editing frozen sources or altering mathematical/solver settings. Verify it leaves f/g/parameters/initial guesses and acceptance unchanged. Capture each raw `opti.stats()` and report fields actually exposed:

- iteration count/status, callback counts and wall/CPU times if present;
- `opti.solve` walltime separately from array/constraint extraction and validation;
- full `controller.solve` walltime and the outer pipeline total;
- relative-reference setup and later diagnostics included in their proper parent timings, without double counting;
- all residuals, objective, action and trajectory differences against the archived solution.

A callback timing sum is not necessarily a complete disjoint solver-time partition. Do not label the difference between total solve and callback time as linear-system time; it also contains other solver work. If factorization or per-iteration timing is absent, mark it unavailable. Any additional timing verbosity/instrumentation should be separately declared, not silently mixed into the baseline. No broad solver migration or options sweep.

Use one profiling process and no other experiment/test workers. Record platform/library versions and relevant thread settings; do not silently change BLAS/OMP thread counts. Other desktop load may remain uncontrolled, so repeat distributions are descriptive. Keep every result, including changed iteration paths/failures. Check original input/source hashes before/after. If the exact frozen replay cannot reproduce acceptable solutions, diagnose reconstruction first rather than report performance speedup.

## Decision after profiling

If initialization dominates startup, discuss controlled pre-initialization separately from sustained runtime. If callbacks dominate, evaluate a narrowly scoped implementation option while preserving dynamics. If iteration count or solver residual/linear-system work dominates, use that evidence before selecting a formulation change. If wrapper/extraction time is material, address that software overhead without changing the NLP. None of these outcomes is established yet.

Direct block parameterization is a later candidate: replace U(4×20) plus 40 block equalities with ten independent four-channel block inputs expanded into the same 20 stage inputs. The physical feasible trajectories and stage objective should be mathematically equivalent for fixed q2, but solver structure, multipliers and numerical behavior can change. It could remove 40 variables and 40 equality rows. No speedup or exact numerical equivalence is assumed, and it is not implemented in this phase. Any later comparison must verify reconstructed U, f/g feasibility and acceptance on the same frozen cases before closed-loop use.
