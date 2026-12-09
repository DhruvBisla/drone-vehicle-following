# Forecast transfer — frozen four-condition check

Four matched rear-shot records compare current CV and causal CTRV on the previously used smooth-lane-change and speed-weave routes. All complete 18 s. Full bearing RMS improves 6.088→2.437° and 9.263→4.424°; full position and common-area RMS also improve. Control variation increases, including during the 4–18 s continuation window. No controller weights, plant, bounds or solver settings changed.

All whole-car FOV-loss fractions and soft outer excursions are zero. The independent audit passes 40,764 checks over 720 intervals / 36,000 physical steps, with positive sampled hard-state margins and no contacts. This is finite transfer evidence, not general robustness or real-time/hardware validation.

- [Technical report and commands](../../docs/forecast-transfer-study.md)
- [Full/startup/continuation table](comparison.md), [complete machine-readable comparison](comparison.json)
- [Tracking and yaw-rate figure](tracking.png) / [PDF](tracking.pdf)
- [Actual camera and offline forecast figure](framing.png) / [PDF](framing.pdf)
- [Frozen protocol](protocol.json), [pre-run offline checks](offline-checks.json)
- [Audit](audit.json), [validation](validation.json), [analysis provenance](analysis-manifest.json)

Windows are full 0–18 s, startup 0≤t<4 and continuation 4≤t≤18. Continuation is not steady state. Common-prefix comparisons are recorded separately from full observed records; all four happen to complete here. Generic old `post12–18`/`transition` fields in individual summaries are retained only as reusable evaluator diagnostics and do not define the primary comparison.

Effective communication is immediate current observation every 100 ms, delay 0 / drop 0 / publication every step, with prescribed computation latency 0. Original cfg communication delay 2 / pub 2 / drop 0.1 and `information_modes=[current_state_cv]` are retained baseline provenance, overridden by the injected channels. CTRV first uses zero turn rate, then only consecutive received heading/timestamp differences. Neither controller receives future truth or analytic route derivatives. CV may log a source rate but does not use it.

Both speed and curvature vary. These are previously studied routes, not new held-out routes, and this is not a pure-curvature mechanism isolation. Accurate current-rate estimates still leave nonzero 2 s forecast error. The raw time histories, startup costs and metric tradeoffs are preserved; no follow-up tuning or extra conditions are added.

`source_snapshot/` preserves numerical source versions; `analysis_snapshot/` and `analysis-manifest.json` preserve audits, tests, plots, reports and evidence hashes. Every record retains summary, decisions, communication, trajectory and fresh 2 ms physical replay. The prior archives/default behavior and paper/Slides/viewer/site are not changed by this task.
