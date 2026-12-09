# Compiled exact derivatives: full closed-loop regression

All four18s records completed, with 356 accepted plans, 36000 fresh2ms physics steps and 65032 independent checks. No rejected control was executed; no retry was needed.

| Case | First pipeline ms | Warm median / p95 / max ms | Warm >200ms | Max state difference | Max input difference |
|---|---:|---:|---:|---:|---:|
| smooth_lane_change/region | 370.81 | 95.71 / 170.54 / 406.05 | 2/88 | 2.99e-14 | 2.83e-14 |
| smooth_lane_change/region_area | 376.84 | 93.47 / 155.29 / 178.06 | 0/88 | 8.53e-14 | 1.49e-14 |
| speed_weave/region | 366.47 | 94.32 / 157.40 / 196.76 | 0/88 | 5.6e-14 | 6.75e-14 |
| speed_weave/region_area | 393.19 | 99.27 / 148.35 / 186.92 | 0/88 | 6.44e-14 | 3.04e-14 |

## Interpretation

Closed-loop states, inputs and camera outcomes agree with the original set-delay runs to floating-point roundoff. This supports this exact backend as an optional implementation improvement for these tested problems. It does not establish equivalence for every nonlinear solve.

The lane/region accepted solution at submit7.8s also has preferred-slack maxdifference5.609e-5m and objective difference2.486e-6 (1.11174818 original versus1.11175067 compiled). Physical/predicted states and controls remain roundoff-close;common/outer slacks match. This finite solver stopping difference is retained,not called bitwise fullsolution equivalence. Independent original cost reconstruction and fullconstraint gate pass for both. Other three maximum objective differences are below2.2e-13. Original episode logs do not record iterationcounts,so no full-episode iteration equality is claimed.

The lane/region record still has warm pipeline misses at submit7.8s and14.4s (59 and40 IPOPT iterations). Allfour first calls also exceed200ms. No tolerance/model/horizon reduction or added tuning was used to hide them. The earlier frozen-problem24warm calls were all below200ms, but they did not cover this full-episode tail. These runs use prescribed simulation scheduling, not a real-time controller.

perf_counter_ns. packet_to_solution_return starts current channel.predict and ends controller.solve return:includes forecast,feedback,waiting propagation,warmshift,parameter/guesssetup,solve/validation and inseparable pre-solve event assembly. Excludes post-return hold-vs-plan diagnostics,post-solve event serialization,plant stepping,final evaluation and file I/O. No logging-time subtraction. controller_total and rawOpti attempt times also saved. Hash/cacheload/construction/probe separate;firstiteration included and separated fromwarm. Probe doesnot prewarm actualOpti.solve. Prescribed simulated200ms independentofelapsedtime.

## Same task outcomes and actual limits

| Case | Whole-box out % | Center RMS | Physical relative area RMS | Preferred outside % | Command change RMS m/s³ | Min altitude / speed / tilt / depth margins |
|---|---:|---:|---:|---:|---:|---|
| smooth_lane_change/region | 0.00 | 0.056690 | 0.275712 | 18.785 | 0.791316 | 4.3457 / 9.2794 / 28.7528 / 12.2405 |
| smooth_lane_change/region_area | 0.00 | 0.037426 | 0.171991 | 0.000 | 0.764796 | 4.3457 / 9.3600 / 29.3423 / 12.2405 |
| speed_weave/region | 0.00 | 0.099083 | 0.226909 | 4.420 | 1.413861 | 4.3140 / 9.9362 / 24.5789 / 11.1720 |
| speed_weave/region_area | 0.00 | 0.125802 | 0.245829 | 5.525 | 1.588161 | 4.1204 / 9.7261 / 24.7980 / 10.9656 |

All actual sampled hard-state margins remain positive, with no contact and no soft-outer excursion. Preferred membership remains soft and may be violated; region+area retains the earlier weave tradeoff. Actual depths use the recorded-car interpolation convention stated in each audit. Finite2ms sampling is not continuous safety or recursive feasibility.

Full costs/slacks, original-model recurrence, q2 blocks, timestamps/channel and waiting/held-input trajectories are independently audited in audit.json and per-case case-audit.json. comparison.json preserves allphysical/predicted array differences, per-case startup/steady runtime distributions and every observed exceedance. Source, library and original archive hashes are verified; libraries were reused without compiling.

## Reproduce with the verified local cache

```sh
.venv/bin/python scripts/run_compiled_set_delay.py --output results/compiled-set-delay-reproduction --prepare
for route in smooth_lane_change speed_weave; do
  for mode in region region_area; do
    .venv/bin/python scripts/run_compiled_set_delay.py --output results/compiled-set-delay-reproduction --route "$route" --mode "$mode"
  done
done
.venv/bin/python tools/audit_set_delay.py results/compiled-set-delay-reproduction
.venv/bin/python tools/analyze_compiled_set_delay.py --output results/compiled-set-delay-reproduction
```

This research replay requires the frozen local archives and verified native libraries referenced by protocol.json. It is not the clean-checkout entry. For a fresh checkout without archives/libraries, use scripts/run_set_based.py (unaccelerated exact default) and docs/run-set-based.md. Explicit native build instructions are in docs/compiled-backend.md.
