# Turning forecast diagnosis — frozen six-condition follow-up

All six new records complete18s. Causal CTRV reduces post12–18s bearing RMS from12.356/12.604/12.857° to0.341/0.187/0.444° for rear/left/right, without changing controller weights, physical parameters or bounds. Three oracle records isolate coherent forecast improvement as a major contributor. The three prior current-CV records are reused unchanged.

The independent audit passes58,446 checks over1,080 intervals/54,000 physics steps;314 tests pass. Actual sampled hard-state margins remain positive, and100ms-sampled whole-car FOV loss is zero. Right-shot common-target area RMS worsens0.0357→0.2100, and causal startup is worse than oracle. These tradeoffs remain in the report. There is no new solver tuning or global-default switch.

- [Technical report and reproduction](../../docs/turning-forecast-diagnosis.md)
- [Matched steady/full/startup table](comparison.md), [machine-readable comparison](comparison.json)
- [Requested-vs-actual bearing PNG](bearing.png) / [PDF](bearing.pdf)
- [Actual camera metrics PNG](framing.png) / [PDF](framing.pdf)
- [Frozen protocol](protocol.json), [validation](validation.json), [independent audit](audit.json)
- [Read-only old-record diagnosis](read-only-diagnosis.json), [analysis provenance](analysis-manifest.json)

## Effective forecast settings

The retained original configuration contains `information_modes=[current_state_cv]` and communication delay2/pub2/drop0.1. These fields are **overridden by the injected forecast channel** and do not describe this experiment's effective settings.

- Current CV baseline and causal CTRV: current observation received every100ms, `delay_steps=0`, `publish_every_steps=1`, `drop_probability=0`, message age0, prescribed computation latency0.
- Oracle: explicitly noncausal exact future route, source age0, prescribed computation latency0. It is a diagnostic, not a deployable repair.
- Causal CTRV: first turn-rate estimate0; subsequent estimates use only wrapped heading differences from consecutive received observations. The same coherent forecast supplies position, velocity, heading, corners and shot-reference derivatives. No route radius/true turn rate/future state enters this estimator.

The source-history/received-history equivalence is specific to this no-delay/no-loss/every-step publication condition. CTRV matches the tested constant-radius route's assumptions exactly; the evidence does not establish varying-curvature, noisy or delayed robustness, continuous safety, real-time operation or hardware sim-to-real validity.

`source_snapshot/` and protocol hashes preserve numerical sources; `analysis_snapshot/` and `analysis-manifest.json` preserve report/audit/plot/test versions and recorded evidence hashes. Each case retains summary, decisions, communication, trajectory, independent audit and2ms physics replay. All failures would have been retained; none of the six new records failed. Oracle-to-causal and rear-to-side gates are logged in per-case summaries. Old timing/pattern archives, default behavior, paper, Slides, viewer and site are not changed by this follow-up.
