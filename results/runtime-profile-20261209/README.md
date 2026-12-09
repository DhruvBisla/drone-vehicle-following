# Serial MPC runtime profile

The dominant measured warm-solve work is exact derivative evaluation. Across24 warm requests, the median measured Hessian callback fraction is62.28% of opti.solve and Jacobian fraction20.25%. Validation takes about0.032ms and is not the main cause. The slower weave t14 problems also need24/28 iterations, versus14/15 elsewhere. Factorization time was not separately exposed and is not inferred from the remaining solver time.

All28 requests succeed with exactly the archived X,U,optimized slacks,actions and objective values. Full used parameters and actual initial guesses are checked at solver entry, including two-stage warm shifting and real held slew input. Repeated problems have bitwise-identical x0,p and zero dual initials; no repeated result seeds the next repetition. No control was executed.

| Frozen case | Submit time [s] | Iterations | Pipeline median [ms] | opti.solve median [ms] | Hessian callbacks [ms] | Jacobian callbacks [ms] |
|---|---:|---|---:|---:|---:|---:|
| smooth_lane_change/region | 4.0 | 15,15,15 | 208.389 | 204.940 | 127.555 | 42.326 |
| smooth_lane_change/region | 14.0 | 15,15,15 | 208.060 | 204.534 | 127.245 | 42.184 |
| smooth_lane_change/region_area | 4.0 | 15,15,15 | 222.216 | 218.357 | 136.038 | 43.789 |
| smooth_lane_change/region_area | 14.0 | 15,15,15 | 216.316 | 212.590 | 132.286 | 43.035 |
| speed_weave/region | 4.0 | 14,14,14 | 196.403 | 192.843 | 119.116 | 39.891 |
| speed_weave/region | 14.0 | 28,28,28 | 381.102 | 377.472 | 240.879 | 74.889 |
| speed_weave/region_area | 4.0 | 15,15,15 | 218.621 | 215.031 | 134.133 | 43.156 |
| speed_weave/region_area | 14.0 | 24,24,24 | 332.465 | 328.819 | 210.008 | 65.682 |

Pipeline here excludes measured solve-entry capture overhead but retains other instrumentation overhead. It covers current channel update,feedback assembly,held-input prediction,cropping,warm alignment,controller setup/solve/acceptance and held-memory restoration. It excludes file I/O,channel-history reconstruction,event/log serialization,debug hold-vs-plan checks,plotting and hardware transport. It is a defined software-pipeline benchmark, not sensor-to-actuator latency.

| Measurement, warm24 | Median [ms] | p95 [ms] | Max [ms] |
|---|---:|---:|---:|
| pipeline_instrumented_ms | 221.4180 | 384.0563 | 390.1395 |
| pipeline_excluding_entry_capture_ms | 217.4684 | 380.6339 | 386.6441 |
| controller_excluding_entry_capture_ms | 216.6979 | 379.9170 | 385.9415 |
| opti_solve_ms | 213.8106 | 377.0128 | 383.2447 |
| entry_capture_ms | 3.5268 | 5.5690 | 7.7765 |
| solution_value_ms | 1.8081 | 1.9202 | 1.9340 |
| validation_ms | 0.0323 | 0.0404 | 0.0418 |
| channel_current_ms | 0.3803 | 0.4067 | 0.4394 |
| feedback_assembly_ms | 0.0111 | 0.0163 | 0.0166 |
| waiting_and_crop_ms | 0.3033 | 0.3442 | 0.3567 |
| warm_alignment_ms | 0.0194 | 0.0271 | 0.0297 |
| parameter_set_ms | 0.1255 | 0.1488 | 0.1543 |
| guess_set_ms | 0.0629 | 0.0695 | 0.0755 |

The raw instrumented pipeline exceeds200ms for23/24 calls; after subtracting the separately measured entry capture,21/24 remain above200ms. Every warm call exceeds100ms. The adjusted median is217.47ms,p95380.63ms,max386.64ms. These selected8 problems with3 repeats do not estimate deployment tail probabilities. The capture overhead median is3.53ms; all other wrapper/timer overhead is retained. The empty clock-pair calibration is recorded in results.json and does not include all Python wrapper/list overhead.

## First use and construction

| Case | Controller constructor [ms] | Waiting-step constructor [ms] | First pipeline excluding capture [ms] | First opti.solve [ms] |
|---|---:|---:|---:|---:|
| smooth_lane_change/region | 183.50 | 1.61 | 2852.32 | 2836.12 |
| smooth_lane_change/region_area | 502.44 | 1.74 | 2950.86 | 2933.50 |
| speed_weave/region | 525.27 | 1.80 | 3011.58 | 2996.02 |
| speed_weave/region_area | 505.87 | 1.91 | 3130.37 | 3110.97 |

Each case uses a fresh controller instance. They share one Python process, so process-global library initialization may differ for the first case. Startup includes first-use solver work and cold solution; those internal shares are not isolated. Large startup is separate from the sustained warm cost. No cold retry occurred.

## What optimization does this evidence support?

The first candidate to review is C-code JIT execution of the same exact CasADi objective/constraint derivative callbacks, with no fast-math or FP contraction. Keep the13-state dynamics,5RK4substeps,N20,all bounds/weights,IPOPT algorithm,exact Hessian and acceptance tolerance. Compile/setup cost must be separately reported. Numerical differences from compiled floating-point evaluation and nonconvex solver paths remain possible and must be checked. This candidate is proposed, not implemented in this profile.

Direct input-block parameterization remains a later mathematically equivalent candidate. Current q2 uses653 scalar variables/1893 constraint rows and retains80 scalar U variables plus40 block equalities. Replacing them with40 independent block controls would remove40 variables/40 equalities, but the dominant measured work is exact callback evaluation, not proven linear-system cost. No speedup is assumed for either candidate.

Original records used two concurrent route workers. Serial results show sustained costs remain, so concurrency alone does not explain the median. Same-model fixed comparators had lower warm cost, so model complexity alone is not an established cause either. The13-state predictor is retained.

## Reproduction and provenance

Frozen protocol: protocol.json. Raw entry vectors and complete stats: trial-*/entered-0.npz and record.json. Raw/adjusted timings,constructors and load: results.json and environment-before/after.json. One profiler process; aggregate load recorded,other desktop work uncontrolled. No thread environment changes. Existing numerical sources and archives are hash-verified before and after.

Run the frozen harness with a new output directory; do not overwrite this28-request archive:

```sh
.venv/bin/python tools/profile_set_runtime.py --output results/runtime-profile-reproduction --prepare
.venv/bin/python tools/profile_set_runtime.py --output results/runtime-profile-reproduction
```
