# Inner-loop MPC: adaptive-barrier comparison

**Decision: retain as an experimental variant.** The adaptive matrix completes 12/18, the same as monotone; the prior soft-outer/lag benchmark completes 17/18. Solving a frozen state did not resolve full-route failure. All physical parameters, framing costs and bounds are unchanged.

- [Matched 18-pair comparison](comparison.md)
- [Independent full-matrix audit](audit.json)
- [CTRV diagnostic](ctrv-diagnostic/README.md) and [audit](audit-ctrv-diagnostic.json)
- [Final tests and regression](validation.json)
- [Full model/decision explanation](../../docs/inner-loop-prediction.md)

`source_snapshot` is the frozen numerical implementation used for the adaptive runs; `source-freeze.json`, `launch.json`, `adaptive-execution-record.json` and `promotion-verification.json` document isolation and subsequent integration into the working tree. `analysis_snapshot` preserves final audit/report scripts and the diagnostic config. Paper, website and physical model assets were not changed by this study.
